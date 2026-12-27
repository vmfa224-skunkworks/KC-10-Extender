# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A hose: the one description of the hose line, shared by bake_kc10.py, add_hose.py and check_hose.py (pure Python, no bpy).
Numbers: layout.CDS, layout.HOSE.   python3 stages/hose_geom.py [--fit]

Plane of the hose: origin = CDS exit, +x forward, +z up (meters), y = the exit's. The chain is rooted at the BASKET (hub = connector Drogue1) and runs forward into the
tunnel: link 0 = coupling + sleeve (rigid, RIG long), then NJ links of SL. phi = angle of a link, looking forward, above level. a = reel value (0 stowed .. 1 trailed).
From A1 on the hub sits on the straight line exit -> basket_point at a * L.
Rest shape = steady towed line (hose weight against cross-flow drag; weight SOLVED to meet basket_point, basket pull FITTED to the measured free-trail curve). The sag
fades as the hose is reeled in (sag()), because nine photos of receivers in contact show a nearly straight hose."""
import math, os, sys
_HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(_HERE))
import layout
_H = layout.HOSE; _C = layout.CDS

# ==================================================================== wiring (layout.HOSE): one basket, the game's own first slot
CONNECTOR, REEL, SWING, LAMP, WAVE = _H['connector'], _H['reel'], tuple(_H['swing']), _H['lamp'], tuple(_H['wave'])      # LAMP 72 drives nothing: no lamp was found in any photo
WAVES = ('slinky', 'droop', 'whip'); KEYED = {REEL, *SWING, *WAVE}; TYPE = layout.TYPE_NAME; PRE = 'kc10_hose_'

# ==================================================================== hose, coupling, basket
HR = _H['hose_diameter'] / 2; SL = 0.577; NPIECE = 2; NJ = 40
DOME = _H['coupling_length']; SLEEVE = _H['ferrule']['length']; SLEEVE_R = _H['ferrule']['diameter'] / 2
RIG = DOME + SLEEVE                      # rigid piece, hub -> front of the ribbed sleeve; the black hose shows from there (the .80 of dims.json ends at the DOME's front)
BASKET_L = _H['basket_length']; assert abs(BASKET_L - _H['rim_to_connector']) < 1e-9
RB = _H['basket_diameter'] / 2; RIBS = _H['ribs']; _r = _H['coupling_diameter'] / 2
VLEN = 26.0                              # m of hose over the whole height of the texture (v = 1 at the hub)
HOSE_U = (.10, .03)                       # texture: u start and width of one turn round the hose. Narrow on purpose: as dense round the hose as along it, else far mip levels wash the white bands out
COUPLING = [(.318, SLEEVE_R + .004, 0), (.318, .066, .05), (.292, .072, .10), (.288, .084, .13), (.262, .104, .20), (.215, .1215, .31), (.150, _r - .0025, .44), (.080, _r, .57),
            (.004, _r, .72), (-.006, _r - .008, .75), (-.006, .080, .82), (.012, .070, .86), (.14, .055, 1)]      # (x forward of the hub, radius, v in the texture): socket ring, white dome, mouth
BANDS = [(DOME + b['at'] - b['w'] / 2, DOME + b['at'] + b['w'] / 2) for b in _H['white_bands']]      # (near, far) m from the hub: `at` counts from the front of the dome
A0, A1 = 0.03, 0.15                      # reel: hub at the exit; hub on the straight line from here on
LIMIT = 14.5                             # deg: largest joint angle at which the links still close
Q = 0.5 * 1.225 * (275 * 0.51444) ** 2; CDN, CF = 1.1, 0.02

def sm(e): e = max(0.0, min(1.0, e)); return e * e * (3 - 2 * e)
def even(e, r=.2):
    """0 .. 1 with an even slope but for soft ends of length r"""
    e = max(0.0, min(1.0, e)); return e * e / (2 * r * (1 - r)) if e < r else 1 - (1 - e) ** 2 / (2 * r * (1 - r)) if e > 1 - r else (e - r / 2) / (1 - r)
def thin(pts, tol):
    """Douglas-Peucker on [(t, v)]: fewest straight pieces within tol"""
    if len(pts) < 3: return pts
    (t0, v0), (t1, v1) = pts[0], pts[-1]; e = lambda i: abs(pts[i][1] - v0 - (v1 - v0) * (pts[i][0] - t0) / (t1 - t0)); k = max(range(1, len(pts) - 1), key=e)
    return [pts[0], pts[-1]] if e(k) <= tol else thin(pts[:k + 1], tol)[:-1] + thin(pts[k:], tol)
def bends(phis):
    """tilt of link 0 and the joint angles, all as 'forward end up', radians"""
    return [phis[0]] + [b - a for a, b in zip(phis, phis[1:])]
def table(rows, a): return next((u + (v - u) * (a - p) / (q - p) for (p, u), (q, v) in zip(rows, rows[1:]) if a <= q), rows[-1][1])
def at(p, x): return next(a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1]) for a, b in zip(p, p[1:]) if a[0] <= x <= b[0])


class Hose:
    EXIT = _C['exit']; AX = _C['axis']; PHI_POD = -math.atan2(AX[2], -AX[0]); TUN_R, TUN_D = _C['tunnel_radius'], _C['tunnel_depth']
    B = layout.basket_point(); AFT, DOWN = EXIT[0] - B[0], EXIT[2] - B[2]; L = math.hypot(AFT, DOWN); LINE = math.atan2(DOWN, AFT)
    NJ, RIG = NJ, RIG; STOT = RIG + NJ * SL
    FOLD = _C['stow_ring_d'] / 2 / RB                                # stowed: ring .35 across [photo]. The ribs close like an umbrella: they keep their length
    STOW = _C['stow_inside'] + BASKET_L                              # stowed hub; the RIM is stow_inside from the exit
    FOLDS = [(0, 1, FOLD), (.05, 1, FOLD), (.18, 1, 1), (1, 1, 1)]      # (reel, length, width): folded until the hub is out of the collar; open 4 m behind it (sooner, the rim touches the belly skin)
    BEND_IN, BEND_OUT = 1.1, .8                                      # below A1 + DEEP_AT: the bend from the tunnel's axis onto the trail line
    DEEP_IN, DEEP_OUT, DEEP_AT = 2.3, .55, .04                       # above it the bend sits DEEP_OUT to DEEP_IN inside: straight through the exit; the fixed THROAT makes the visible bend
    WALL = TUN_D + .05; HIDE, HIDE_LOW = .04, WALL + .45             # the drawn sliding hose ends .04 to .56 inside the exit; the throat (fixed hose) runs on through the end wall
    THROAT = WALL + .09; THROAT_R = .95 * HR; THROAT_JOINTS, THROAT_BACK = (.38, .60, .82), (.9, .6, .4); THROAT_AFT = .45
    HIDDEN = .9                                                      # deeper than this a cut through the wall of the dark tunnel cannot be seen (checker: info)
    T_BASKET = 750.0                                                 # N, fitted: --fit
    SAG_IN, SAG_FROM, SAG_TO = .35, .82, 1.0                         # share of the free sag left once the hose is reeled in to SAG_FROM [nine contact photos: -.48 .. +.28 m, mostly 0 .. .13, against .41 free]
    def __init__(s): s._m = None; s._r = {}
    def sag(s, a): return s.SAG_IN + (1 - s.SAG_IN) * sm((a - s.SAG_FROM) / (s.SAG_TO - s.SAG_FROM))
    def nodes_s(s): return [0.0] + [RIG + SL * i for i in range(NJ + 1)]
    def links(s): return [RIG] + [SL] * NJ
    def free_line(s, w, n=400, T0=None):
        """phi(s) of the towed line, s from the hub; level at the basket (measured)"""
        T0 = T0 or s.T_BASKET; h = s.STOT / n; d = 2 * HR; phi, T = 0.0, T0; out = [phi]
        for _ in range(n):
            phi += h * (w * math.cos(phi) - Q * d * CDN * math.sin(phi) ** 2) / T
            T += h * (Q * d * math.pi * CF * math.cos(phi) ** 2 + w * math.sin(phi)); out.append(phi)
        def f(x):
            if x >= s.STOT: return out[-1]
            i = min(n - 1, int(x / h)); return out[i] + (out[i + 1] - out[i]) * (x / h - i)
        return f
    def basket(s, a):
        """hub. a >= A1: on the straight line; a <= A0: on the tunnel's axis; between: rest() finds the height"""
        if a >= A1: return (-a * s.L * math.cos(s.LINE), -a * s.L * math.sin(s.LINE))
        if a >= A0: d = A1 * s.L * (a - A0) / (A1 - A0); return (-d * math.cos(s.LINE), s.rest(a)[2])
        d = s.STOW * (1 - a / A0); return (d * math.cos(s.PHI_POD), d * math.sin(s.PHI_POD))
    def chain(s, phis, a, start=None):
        p = [start or s.basket(a)]
        for l, f in zip(s.links(), phis): p.append((p[-1][0] + l * math.cos(f), p[-1][1] + l * math.sin(f)))
        return p
    @staticmethod
    def crossing(p):
        """(z at x = 0, arc length to it); a chain that is too short is lengthened straight on"""
        g = 0.0
        for (x0, z0), (x1, z1) in zip(p, p[1:]):
            l = math.hypot(x1 - x0, z1 - z0)
            if x1 >= 0 or (x1, z1) == p[-1]: t = -x0 / (x1 - x0); return z0 + t * (z1 - z0), g + t * l
            g += l
    def rest(s, a, free=None):
        if free: return s._rest(a, free)
        if a not in s._r: s._r[a] = s._rest(a, s.model()[1])
        return s._r[a]
    def _rest(s, a, free):
        """(link angles, c, hub height) at reel a: phi = (1-B)(sag * free(s) + c) + B * tunnel axis, B = 1 inside the body. a >= A1: c such that the chain passes the exit; below: c fades out, the hub's height follows"""
        if a <= A0: return [s.PHI_POD] * (NJ + 1), 0.0, (0.0 if a == A0 else s.basket(a)[1])
        k = s.sag(a); mid = [RIG / 2] + [RIG + SL * (i + .5) for i in range(NJ)]; t = min(1.0, (a - A0) / (A1 - A0)); u = sm((a - A1) / s.DEEP_AT)
        bi = s.BEND_IN * t + u * (s.DEEP_IN - s.BEND_IN); bo = s.BEND_OUT - u * (s.BEND_OUT + s.DEEP_OUT); p0 = (-a * s.L * math.cos(s.LINE), -a * s.L * math.sin(s.LINE)) if a >= A1 else (-A1 * s.L * t * math.cos(s.LINE), 0.0)
        def shape(c, S):
            B = [1 - sm((S - m + bi) / (bi + bo)) for m in [.8 * RIG] + mid[1:]]
            return [(1 - b) * (k * free(m) + c) + b * s.PHI_POD for b, m in zip(B, mid)]
        def cross(c):
            S = math.hypot(*p0)
            for _ in range(12): z, S1 = s.crossing(s.chain(shape(c, S), a, p0)); S = .5 * S + .5 * S1
            return z, S
        if a < A1: c = s._rest(A1, free)[1] * t; z, S = cross(c); return shape(c, S), c, -z
        lo, hi = -0.6, 0.6
        for _ in range(32):
            c = (lo + hi) / 2
            if cross(c)[0] < 0: lo = c
            else: hi = c
        return shape(c, cross(c)[1]), c, p0[1]
    def solve_weight(s, T0=None):
        lo, hi = 1.0, 160.0
        for _ in range(24):
            w = (lo + hi) / 2
            if s.rest(1.0, s.free_line(w, T0=T0))[1] > 0: lo = w
            else: hi = w
        return w
    def model(s):
        if not s._m: w = s.solve_weight(); s._m = (w, s.free_line(w))
        return s._m
    def exit_angle(s, a, d=.40):
        """direction of the sliding hose at reel a from the exit to d inside: the part in which its drawn end lies"""
        ph = s.rest(a)[0]; p = s.chain(ph, a); (z0, S), n = s.crossing(p), s.nodes_s(); j = max(q for q in range(len(n) - 1) if n[q] <= S + d); l = S + d - n[j]
        return math.atan2(p[j][1] + l * math.sin(ph[j]) - z0, p[j][0] + l * math.cos(ph[j]))
    def throat(s, n=12):
        """[(x, z)] from THROAT_AFT outside to THROAT inside: straight on the line of the sliding hose at reel 1, then one smooth bend toward the tunnel's axis"""
        f0 = s.exit_angle(1.0); d0, d1 = .38, 1.04; h = (s.THROAT - d0) / 200; at0 = lambda d: (d * math.cos(f0), d * math.sin(f0)); p = [at0(d0)]
        for i in range(200): f = f0 + (s.PHI_POD - f0) * even((i + .5) * h / (d1 - d0)); p.append((p[-1][0] + h * math.cos(f), p[-1][1] + h * math.sin(f)))
        return [at0(-s.THROAT_AFT), at0(0)] + [p[round(i * 200 / (n - 2))] for i in range(n - 1)]
    def throat_tilt(s):
        """[(a, rad)] turn of the throat about the exit: it stays tangent to the sliding hose at every reel value"""
        f0 = s.exit_angle(1.0); return thin([(a, s.exit_angle(a) - f0) for a in [A1 + (1 - A1) * i / 170 for i in range(171)]], math.radians(.05))
    def reel_table(s, step=0.005, tol=0.002):
        """curves on the reel value: tilt [(a, rad)], joints [[(a, rad)]] * NJ, hub along / across the line [(a, m)], arc [(a, m)]"""
        n = round(1 / step); A = sorted({round(i * step, 6) for i in range(n + 1)} | {A0, A1}); R = [s.rest(a) for a in A]; B = [bends(r[0]) for r in R]
        P = [s.basket(a) if a <= A0 or a >= A1 else (-A1 * s.L * (a - A0) / (A1 - A0) * math.cos(s.LINE), r[2]) for a, r in zip(A, R)]; c, q = math.cos(s.LINE), math.sin(s.LINE)
        al = [(a, -p[0] * c - p[1] * q) for a, p in zip(A, P)]; ac = [(a, -p[0] * q + p[1] * c) for a, p in zip(A, P)]
        arc = [(a, s.crossing(s.chain(r[0], a, p))[1] if p[0] < 0 else -math.hypot(*p)) for a, r, p in zip(A, R, P)]; T = math.radians(tol)
        return dict(tilt=thin([(a, b[0]) for a, b in zip(A, B)], T), joints=[thin([(a, b[j + 1]) for a, b in zip(A, B)], T) for j in range(NJ)], along=thin(al, 1e-4), across=thin(ac, 1e-4), arc=arc)


HOSE = Hose()
MEASURED = [(-x, -z) for x, z in _H['curve'][1:-1]]
def misfit(free=None):
    h = HOSE; p = h.chain(h.rest(1.0, free)[0], 1.0); p = [(p[0][0] - BASKET_L, p[0][1])] + p
    return [(round(-x, 1), round(at(p, x) - z, 3)) for x, z in MEASURED]


if __name__ == '__main__':
    h = HOSE; rms = lambda m: (sum(e * e for _, e in m) / len(m)) ** .5
    if '--fit' in sys.argv:
        for T0 in (450, 600, 750, 900, 1300): w = h.solve_weight(T0); m = misfit(h.free_line(w, T0=T0)); print('T', T0, 'w %.2f kg/m' % (w / 9.81), 'rms %.3f' % rms(m), m)
    w, free = h.model(); print('L %.3f line %.2f deg, axis %.2f deg, chain %.2f, hose weight %.2f kg/m' % (h.L, math.degrees(h.LINE), math.degrees(h.PHI_POD), h.STOT, w / 9.81), 'minus photo', misfit(), 'rms %.3f' % rms(misfit()))
    for a in (1, .95, .9, .8, .7, .5, .3, .2, .15, .149, .1, .07, .05, .031):
        ph, c, _ = h.rest(a); p = h.chain(ph, a); b = bends(ph); z, S = h.crossing(p); q = [e for e in p if e[0] < 0]; sg = max((e[0] * p[0][1] / p[0][0] - e[1] for e in q), default=0)
        print('a %.3f c %+.2f tilt %.2f  max joint %.2f  S %.3f  at exit %.5f  sag %.2f  end x %.2f z %.2f  hub %.2f %.2f' % (a, math.degrees(c), math.degrees(b[0]), max(abs(math.degrees(v)) for v in b[1:]), S, z, sg, *p[-1], *p[0]))
    print('phi', [round(math.degrees(v), 1) for v in h.rest(1.0)[0]]); print('throat', [(round(x, 2), round(z, 3)) for x, z in h.throat()]); print('bands from the hub', [(round(a, 2), round(b, 2)) for a, b in BANDS])
