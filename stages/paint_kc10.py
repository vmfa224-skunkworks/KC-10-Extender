# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, surface stage 2: base color of the livery "60th AMW Travis" (87-0119) for the three texture sets.
blender -b DIR/kc10_painted.blend -P stages/paint_kc10.py -- --out DIR [--fin-picture LEFT.png] [--fin-picture-right RIGHT.png] [--scale 1]
-> DIR/base/<image>.png (clean, input of detail_kc10.py), DIR/<image>.png (same, detail_kc10.py overwrites it), DIR/base/mark_<set>.npy, the blend.
No bake: every color is computed per texel from its world position (meters, stations aft of the nose), so left and right are drawn, never mirrored.
--fin-picture = an extra picture for the LEFT side of the fin, optional (picture's left = toward the nose). The right side gets --fin-picture-right or, without it,
the same picture mirrored: the nose end stays toward the nose on both sides."""
import sys, os, math
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import bpy
from mathutils import Vector
import surf_kc10 as S
L = S.L
ART = os.path.join(S.HERE, 'paint_art')

# ---- colors, sRGB, judged from photos
C = {S.SKIN: (111, 119, 126), S.WELL: (178, 181, 176), S.DARK: (25, 26, 28), S.METAL: (186, 187, 188), S.LIGHT: (190, 193, 192), S.WHITE: (222, 222, 216), S.STEEL: (138, 137, 134), S.GLASS: (20, 25, 30), S.DUCT: (118, 122, 125), S.TIRE: (33, 33, 34), S.HOT: (94, 76, 62), S.RED: (160, 32, 26), S.PALE: (150, 178, 166)}
GAP_COL = (46, 49, 52)                                             # closed door gaps
MARK = (24, 25, 28); BLACK = (28, 29, 31); LINE = (52, 56, 60); ORANGE = (222, 142, 34); BARE = (170, 173, 176); CREAM = (206, 205, 180); REDP = (166, 36, 30); TAG = (214, 214, 208); BRONZE = (100, 86, 68); BROWN = (92, 60, 34)

# ---- places, x = meters aft of the nose, z = side view height (from photos laid back onto the model)
# name, object, station, height, width, height on the skin, side (0 both), strength
MARKS = [('usaf_side', 'kc10_fuselage_body', 7.70, .855, 3.66, .385, 0, .96), ('star', 'kc10_fuselage_body', 38.45, .66, 1.62, .845, 0, .94), ('w60', 'kc10_fuselage_body', 3.15, -1.32, 1.28, .23, 0, .92), ('w349', 'kc10_fuselage_body', 3.22, -1.62, 1.50, .22, 0, .92),
         ('badge_amc', 'kc10_fuselage_body', 6.20, .06, .80, .84, 0, .88), ('badge_afr', 'kc10_fuselage_body', 7.15, .06, .80, .84, 0, .88), ('chief', 'kc10_fuselage_body', 6.21, -.625, .62, .075, 1, .9), ('second', 'kc10_fuselage_body', 14.67, -.185, .86, .145, 0, .85),
         ('data', 'kc10_fuselage_body', 3.0, -.45, .42, .060, 0, .8), ('rescue', 'kc10_fuselage_body', 5.05, .55, .30, .055, 0, .8),
         ('serial', 'kc10_tail_fin', 49.30, 7.995, 1.10, .31, 0, .96), ('amc', 'kc10_tail_fin', 49.945, 8.79, .85, .32, 0, .96)]
FLAG = (50.225, 9.76, 1.25, .62)                                   # x, z, width, height
FIN_STRIP = ((50.92, 9.35), (49.98, 7.80), .155)                   # cream strip in three pieces, .155 wide
BAND = (11.41, 11.79)                                              # white band round the fin top
FIN_PICTURE = dict(xr=49.70, z=7.24, h=1.56)                         # center and height: 3.64 x 1.56 m. Largest place that keeps band, flag, AMC, serial and strip (.05 m clear of the serial); 5.4 x 2.3 m at (49.95, 7.55) if AMC, serial and strip went
# outlines on the side: x0, x1, z0, z1, side (0 both), corner radius, line width, dash (0 = solid), strength
DOORS = [(4.62, 5.45, -.46, 1.47, 0, .12, .050, 0, .95), (14.13, 15.20, -.42, 1.50, 0, .18, .045, .26, .95), (25.94, 27.01, -.46, 1.47, 0, .15, .018, 0, .60), (41.14, 42.21, -.46, 1.47, 0, .15, .018, 0, .60),
         (9.77, 13.37, -.47, 2.30, 1, .07, .020, 0, .85), (5.72, 6.70, -.90, -.53, 1, .02, .040, 0, .95), (6.62, 7.58, -1.90, -1.16, 0, .05, .014, 0, .5), (7.92, 8.88, -1.90, -1.16, 0, .05, .014, 0, .5), (17.35, 17.75, -1.25, -.75, 1, .05, .016, 0, .7)]
DRIP = [((4.45, 1.47+.06), (5.60, 1.62), 0), ((13.85, 1.60), (15.40, 1.65), 0), ((25.85, 1.60), (27.10, 1.52), 0), ((9.70, 2.45), (13.45, 2.45), 1)]      # drip lines over the doors, hinge fairing of the cargo door
WINDOWS = [(22.68, .65, .135, .21), (32.90, .70, .135, .21)]       # x, z, half sizes, both sides
ROUND = [(5.05, 1.00, .115), (14.70, 1.05, .115), (26.50, 1.05, .115), (41.75, 1.10, .115)]                        # round door windows
STRIPS = [(7.63, 9.45, .50, .17), (34.85, 36.62, .65, .19)]        # cream formation strips: x0, x1, z, height
TAGS = [(12.05, 0., .16, .20, 1), (10.4, -.30, .16, .06, 1), (11.4, -.30, .16, .06, 1), (4.30, .10, .12, .16, 0), (15.45, .95, .10, .08, 0), (13.75, .30, .10, .12, 0), (27.2, .85, .10, .10, 0), (40.95, .85, .10, .10, 0), (21.9, -.35, .22, .08, 0)]
LAMPS = [(20.10, -.05, .07), (21.22, -1.0, .075), (6.145, -1.36, .10)]                                             # round lamps, both sides
RINGS = [(14.30, -2.0, .15), (16.05, -2.22, .15), (20.10, -.95, .12), (13.95, .70, .055), (3.30, -.78, .07)]       # ringed discs and ports, both sides
PORTS = [(15.05, -1.20, .035, -1), (15.05, -1.48, .035, -1), (15.05, -1.63, .035, -1), (2.35, -.95, .03, 0), (5.60, -.10, .03, 0)]      # dark round ports
SLOTS = [(48.75, 1.50, .24, .09, -1), (49.10, 1.50, .24, .09, -1), (51.78, .98, .22, .05, 0), (46.40, 1.25, .30, .10, -1), (18.08, -.93, .18, .35, 1)]      # dark rectangles
KEEL = (.11, 22.3, 40.4)                                           # orange belly stripe: half width, from, to
DRAINS = [(29.20, 2.9, .055), (32.35, 2.9, .055), (35.30, 1.0, 0.), (38.20, 1.0, 0.), (44.35, .35, 0.)]            # black lines across the belly: x, half length, wave height
DIR = L.LIGHTS['pilot_director']
STAR_WING = {('L', 1): (22.45, .47, 2.0, .80), ('R', 0): (19.15, .50, 2.45, .62)}                                  # (wing, 0 below / 1 above): |y|, chord fraction, width, strength
WING_DEG = 26.6
RED_LINES = [(17.70, .30), (22.45, .30)]                            # under both wings ahead of the outboard aileron's ends: |y|, from this chord fraction to the hinge
SPOILERS = [(*L.CONTROL_SPANS['spoiler_inner'], (5.6,)), (*L.CONTROL_SPANS['spoiler_outer'], tuple(L.CONTROL_SPANS['spoiler_joints']))]
SLAT_C = .125                                                      # rear edge of the slats on top, share of the chord


# ------------------------------------------------------------------ helpers
class Stencil:
    """flat stencil laid on the skin: uv(P) = meters right / up as the reader sees them. c = center, n = outward normal, r = reading direction"""
    def __init__(s, c, n, r): n = np.array(n, float); n /= np.linalg.norm(n); r = np.array(r, float); r -= n*(r@n); r /= np.linalg.norm(r); s.c, s.n, s.r, s.u = np.array(c, float), n, r, np.cross(n, r)

    @classmethod
    def side(cls, tree, xr, z, side, w, h):
        """on the side of the body or fin, side +1 left / -1 right; normal = mean skin normal under the art; reads nose to tail on the left, tail to nose on the right"""
        d = Vector((0, -side, 0)); N = Vector(); c = tree.ray_cast(Vector((L.X(xr), 9*side, z)), d)[0]
        if c is None: S.die(f'marking off the skin at x {xr} z {z}')
        for a in (-.4, 0, .4):
            for b in (-.4, 0, .4): q = tree.ray_cast(Vector((L.X(xr)+a*w, 9*side, z+b*h*.8)), d); N += (q[1] if q[1].dot(d) < 0 else -q[1]) if q[0] is not None else Vector()
        return cls(c, N, (-side, 0, 0))

    def uv(s, P): q = P-s.c; return q@s.r, q@s.u
    def near(s, P, fn, w, h, deep=.6): return np.nonzero((np.abs((P-s.c)@s.n) < deep) & (fn@s.n > .3) & (np.abs((P-s.c)@s.r) < w/2) & (np.abs((P-s.c)@s.u) < h/2))[0]


def masks(): return {f[:-4]: S.load_png(os.path.join(ART, f))[..., 0] for f in os.listdir(ART) if f.endswith('.png')}


def sample(a, u, v, w, h, px):
    """mask a laid on w x h meters, box-filtered to the texel size px, bilinear, 0 outside"""
    k = max(1, int(a.shape[1]/w*px/1.1)); H, W = a.shape[0]//k*k, a.shape[1]//k*k; a = a[:H, :W].reshape(H//k, k, W//k, k).mean((1, 3)); H, W = a.shape; a = np.pad(a, 1)
    x, y = np.clip((u/w+.5)*W+.5, 0, W+.999), np.clip((v/h+.5)*H+.5, 0, H+.999); i, j = x.astype(int), y.astype(int); fx, fy = x-i, y-j
    return (a[j, i]*(1-fx)+a[j, i+1]*fx)*(1-fy)+(a[j+1, i]*(1-fx)+a[j+1, i+1]*fx)*fy


def box(dx, dz, hx, hz, r): a, b = np.abs(dx)-hx+r, np.abs(dz)-hz+r; return np.hypot(np.maximum(a, 0), np.maximum(b, 0))+np.minimum(np.maximum(a, b), 0)-r
def soft(d, px): return np.clip(d/px+.5, 0, 1)
def stroke(d, w, px): return np.clip((np.maximum(w, px)/2-np.abs(d))/px+.5, 0, 1)*np.minimum(1, w/px)
def mix(c, col, a): a = np.broadcast_to(a, len(c))[:, None]; return c*(1-a)+np.array(col, float)/255*a


def put(c, mk, q, P, fn, a, w, h, px, col=MARK, k=.95, say=None):
    """mask a on stencil q in color col"""
    i = q.near(P, fn, w, h)
    if not len(i): return c
    u, v = q.uv(P[i]); t = np.median(px[i]); e = sample(a, u, v, w, h, t); c[i] = mix(c[i], col, e*k); mk[i] |= e > .05
    if say: S.say('mark', say, 'x %.2f y %.2f z %.2f' % (L.NOSE_X-q.c[0], q.c[1], q.c[2]), 'texels/m %.0f' % (1/t), 'covers %.0f %% of its plane' % (100*(px[i]**2*(fn[i]@q.n)).sum()/(w*h)))
    return c



def line(d, w, px, a=1.): return stroke(d, w, px)*a
def seg(x, z, a, b):
    """distance to the segment a-b in the side view"""
    dx, dz = b[0]-a[0], b[1]-a[1]; t = np.clip(((x-a[0])*dx+(z-a[1])*dz)/(dx*dx+dz*dz), 0, 1); return np.hypot(x-a[0]-t*dx, z-a[1]-t*dz)


# ------------------------------------------------------------------ fuselage
def paint_body(c, P, fn, k, px, mk, A, glass):
    x, y, z = P.T; xr = L.NOSE_X-x; side = np.sign(y); ay = np.abs(y); skin = k == S.SKIN; on = skin & (np.abs(fn[:, 1]) > .22); top = skin & (fn[:, 2] > .5)
    near = lambda x0, x1, z0, z1, s: np.nonzero(on & ((s == 0) | (side == s)) & (xr > x0-.25) & (xr < x1+.25) & (z > z0-.25) & (z < z1+.25))[0]
    def fill(i, d, col, a=1.): c[i] = mix(c[i], col, soft(-d, px[i])*a); mk[i] |= d < 0
    for x0, x1, z0, z1, s, r, w, dash, a in DOORS:
        i = near(x0, x1, z0, z1, s); u, v = xr[i]-(x0+x1)/2, z[i]-(z0+z1)/2; d = box(u, v, (x1-x0)/2, (z1-z0)/2, r); e = stroke(d, w, px[i])*a
        if dash: t = np.where(np.abs(np.abs(u)-(x1-x0)/2) < np.abs(np.abs(v)-(z1-z0)/2), v, u); e = e*(np.abs((t/dash) % 1-.5) < .34)
        c[i] = mix(c[i], LINE if w < .03 else BLACK, e); mk[i] |= np.abs(d) < w
    for p, q, s in DRIP: i = near(p[0], q[0], min(p[1], q[1]), max(p[1], q[1]), s); c[i] = mix(c[i], LINE, stroke(seg(xr[i], z[i], p, q), .028, px[i])*.85)
    for xc, zc, hx, hz in WINDOWS: i = near(xc-hx, xc+hx, zc-hz, zc+hz, 0); d = box(xr[i]-xc, z[i]-zc, hx, hz, .13); fill(i, d-.03, (150, 154, 157)); fill(i, d, (84, 91, 97))
    for xc, zc, r in ROUND: i = near(xc-r, xc+r, zc-r, zc+r, 0); d = np.hypot(xr[i]-xc, z[i]-zc)-r; fill(i, d-.025, (146, 150, 153)); fill(i, d, (62, 68, 73))
    for x0, x1, zc, h in STRIPS: i = near(x0, x1, zc, zc, 0); d = box(xr[i]-(x0+x1)/2, z[i]-zc, (x1-x0)/2, h/2, .01); fill(i, d-.012, (84, 90, 94)); fill(i, d, CREAM); c[i] = mix(c[i], (110, 114, 112), stroke(xr[i]-(x0+x1)/2, .012, px[i])*(d < 0))
    for xc, zc, w, h, s in TAGS: i = near(xc-w, xc+w, zc-h, zc+h, s); fill(i, box(xr[i]-xc, z[i]-zc, w/2, h/2, .008), TAG, .85)
    for xc, zc, r in LAMPS: i = near(xc-r, xc+r, zc-r, zc+r, 0); d = np.hypot(xr[i]-xc, z[i]-zc)-r; fill(i, d-.014, (66, 70, 74)); fill(i, d, (218, 220, 218))
    for xc, zc, r in RINGS: i = near(xc-r, xc+r, zc-r, zc+r, 0); d = np.hypot(xr[i]-xc, z[i]-zc)-r; c[i] = mix(c[i], LINE, stroke(d, .018, px[i])*.85); c[i] = mix(c[i], (134, 141, 146), soft(-d-.01, px[i])*.6); mk[i] |= d < 0
    for xc, zc, r, s in PORTS: i = near(xc-r, xc+r, zc-r, zc+r, s); fill(i, np.hypot(xr[i]-xc, z[i]-zc)-r, BLACK)
    for xc, zc, w, h, s in SLOTS:
        i = near(xc-w, xc+w, zc-h, zc+h, s); d = box(xr[i]-xc, z[i]-zc, w/2, h/2, .02)
        if h > .3: fill(i, d-.03, (150, 154, 157))
        fill(i, d, (26, 28, 30), .95)
    i = near(4.7, 5.4, -2.5, -2.0, 0); d = np.abs((xr[i]-5.0)*.6+(z[i]+2.25)*.8)-.030; fill(i, np.maximum(d, np.hypot(xr[i]-5.0, z[i]+2.25)-.17), (30, 32, 34))      # scoops ahead of the nose wheel well
    i = np.nonzero(k == S.HOT)[0]; c[i] = np.array((52, 48, 45))/255      # sooty trough of the power unit exhaust
    # black nose cap, faint radome joint
    i = np.nonzero(skin & (xr < 1.6))[0]; e = soft(xr[i]-.59, px[i]); c[i] = np.array(BLACK)/255*(1-e)[:, None]+c[i]*e[:, None]; mk[i] |= xr[i] < .59; t = np.clip((z[i]+1.4)/2, 0, 1); c[i] = mix(c[i], LINE, stroke(xr[i]-(.92-.27*t)-.02, .014, px[i])*.55*(xr[i] > .60))
    # bare frames round the cockpit panes
    i = np.nonzero(skin & (xr > .7) & (xr < 3.7) & (z > .15) & (z < 1.70) & (ay < 2.6))[0]; d = np.array([glass.find_nearest(Vector(q))[3] for q in P[i]]) if len(i) else np.zeros(0); c[i] = mix(c[i], (186, 189, 190), soft(.085-d, px[i])*.95); mk[i] |= d < .085
    crown(c, xr, y, top, px, mk)
    c[:] = belly(c, P, fn, skin, px, mk)
    if S.mouth_r(P[:1]) is not None: c[(k == S.DARK) & (xr > 42.6) & (y < -.45) & (z < -.8)] = np.array((66, 71, 75))/255      # walls of the recess
    else:                                  # square of darker primer round the hose opening, only when the model has no recess there
        i = np.nonzero(skin & (fn[:, 2] < .1) & (xr > 43.3) & (xr < 45.1) & (y < -.2) & (y > -1.7) & (z < -.6))[0]; d = box(xr[i]-44.175, y[i]+.925, .525, .425, .04); c[i] = mix(c[i], (88, 94, 99), soft(-d, px[i])*.8); c[i] = mix(c[i], LINE, stroke(d, .018, px[i])*.8)
    return c


def crown(c, xr, y, top, px, mk):
    """boom receptacle: outline, lead-in bars, plate and slot, six-digit serial ahead of it is a stencil (top_front_receptacle.jpg, top_desert.jpg)"""
    R = L.RECEPTACLE_MARKING; (a, b), w = R['outline_x'], R['line_width']; i = np.nonzero(top & (xr > a-.2) & (xr < b+.2) & (np.abs(y) < 1.0))[0]
    if not len(i): return
    X_, Y_, q = xr[i], np.abs(y[i]), px[i]
    def fill(d, col, k=1.): c[i] = mix(c[i], col, soft(-d, q)*k); mk[i] |= d < 0
    hw = np.interp(X_, (a, a+.10, a+.25, a+.45, b), (.22, .37, .44, .47, R['half_width_rear'])); bow = X_-.10*(1-(Y_/.74)**2)      # rear edge bowed aft
    d = np.maximum(Y_-hw, np.maximum(a-X_, bow-b+.10)); c[i] = mix(c[i], BLACK, soft(-np.maximum(d, -(d+w*1.35)), q)); mk[i] |= d < 0
    inn = d < -w*1.2
    fill(np.maximum(np.abs(X_-R['cross_bar_x']-.03+.10*(Y_/.5)**2-.05)-.040, np.where(inn, -1, 1)), BLACK); fill(np.maximum(Y_-.038, np.maximum(R['cross_bar_x']-X_, X_-3.52)), BLACK)
    for x0, h in ((3.02, .40), (3.30, .28)): t = X_-x0-.10*Y_; fill(np.maximum(np.abs(t)-.038, Y_-h), BLACK); fill(np.maximum(np.abs(X_-x0-.10*h-.05)-.06, np.abs(Y_-h+.035+(X_-x0-.10*h)*.35)-.035), BLACK)
    fill(box(X_-4.06, Y_, .60, .25, .02), (150, 153, 148)); fill(box(X_-3.92, Y_, .42, .165, .02), (92, 88, 76)); fill(box(X_-3.72, Y_, .20, .15, .01), (52, 50, 46)); fill(box(X_-4.38, Y_, .12, .16, .01), (120, 118, 108))
    fill(np.maximum(np.abs(Y_-.05-(4.24-X_)*.16)-.022, np.abs(X_-4.02)-.20), (190, 186, 172))      # guide rails of the slot


def belly(c, P, fn, on, px, mk):
    """orange stripe and black cross lines: body, gear doors, operator's housing"""
    w, x0, x1 = KEEL; xr = L.NOSE_X-P[:, 0]; y = P[:, 1]; ay = np.abs(y); on = on & (fn[:, 2] < -.35); e = on*soft(w-ay, px)*soft(xr-x0, px)*soft(x1-xr, px)
    for q, h, a in DRAINS: d = on*stroke(xr-q-a*np.sin(y*9.), .035, px)*soft(h-ay, px); c = mix(c, (30, 32, 34), d*.88)
    c = mix(c, ORANGE, e*.95); mk |= e > .3; return c


def paint_director(c, P, fn, px, mk, A):
    """pilot director light strips: black, thin light rim, letters and unlit lenses. Front to rear: U .. D left, A .. F right. [guess: the usual
    layout of such strips, lengths scaled to this one; not seen on a photo of a KC-10.] Letters stand upright for a receiver behind and below: their tops point aft."""
    x, y, z = P.T; xr = L.NOSE_X-x; a, b = DIR['x']; yc = abs(DIR['y'][0]); hw = DIR['width']/2; on = (fn[:, 2] < -.6) & (np.abs(np.abs(y)-yc) < hw+.05) & (z < -2.6) & (xr > a-.05) & (xr < b+.05); dy = np.abs(y)-yc; d = box(xr-(a+b)/2, dy, (b-a)/2, hw, .03); c = mix(c, (92, 96, 100), on*stroke(d+.022, .018, px)); lens = (150, 153, 150); ln = b-a; f = (xr-a)/ln
    for s, ends in ((1, 'UD'), (-1, 'AF')):
        m = on & (np.sign(y) == s)
        for t, ch in ((.135, ends[0]), (.865, ends[1])): c = put(c, mk, Stencil((L.X(a+t*ln), s*yc, -2.82), (0, 0, -1), (0, -1, 0)), P, fn*m[:, None], A['pdl'+ch], .17, .63, px, (186, 190, 190))
        if s > 0: c = mix(c, (40, 92, 62), m*soft(-box((f-.500)*ln, dy, .126, .09, .01), px))
        if s > 0: marks = [(t, .199, .060, g) for t, g in ((.229, 1), (.354, 1), (.646, -1), (.771, -1))]
        else: marks = [(t, .253, .035, 0) for t in (.289, .430, .570, .711)]+[(t, .081, .045, 0) for t in (.218, .359, .500, .641, .782)]
        for t, hl, hh, g in marks:
            u = (f-t)*ln; e = np.maximum(np.abs(dy)-2*hh*np.clip((hl-g*u)/(2*hl), 0, 1), np.abs(u)-hl) if g else box(u, dy, hl, hh, .006); c = mix(c, lens, m*soft(-e, px))
    mk |= on; return c


# ------------------------------------------------------------------ tail
def fin_le(z):
    import part_tail as T
    return np.interp(z, [q[0] for q in T.FIN_ROWS], [q[1] for q in T.FIN_ROWS])
def fin_line(z, key): (xa, za), (xb, zb) = L.FIN[key]; return xa+(xb-xa)*(z-za)/(zb-za)
def hinge(z): return fin_line(z, 'rudder_hinge')


def flag_color(u, v):
    """US flag, u 0 hoist .. 1 fly, v 0 bottom .. 1 top"""
    c = np.where((np.floor((1-v)*13).astype(int) % 2 == 0)[:, None], np.array((158, 38, 46.)), np.array((222, 222, 216.))); un = (u < .4) & (v > 6/13); c[un] = (50, 54, 92)
    uu, vv = u/.4*12, (v-6/13)/(7/13)*10; i, j = np.round(uu), np.round(vv); ok = un & (i >= 1) & (i <= 11) & (j >= 1) & (j <= 9) & ((i+j) % 2 == 0); r = np.hypot((uu-i)/12*.4*1.9, (vv-j)/10*7/13); c[ok & (r < .021)] = (222, 222, 216); return c



def paint_fin(c, n, P, fn, k, px, mk, A):
    xr = L.NOSE_X-P[:, 0]; z = P[:, 2]; on = (np.abs(fn[:, 1]) > .5) & (k == S.SKIN); rud = 'rudder' in n; skin = k == S.SKIN
    ln = lambda d, w=.014, a=.6: mix(c, LINE, on*stroke(d, w, px)*a)
    if not rud:
        c = ln(np.where((z > 6.85) & (z < 11.2), (xr-fin_le(z)-.34)*.72, 9.)); c = ln(np.hypot(xr-48.3, z-8.87)-.13, .014, .7)      # joint behind the leading edge, round cover
        for xx, zz in ((46.6, 7.1), (47.7, 8.3), (49.8, 10.5)):
            for o in (-.06, .06): t = (xr-xx)*.70+(z-zz)*.71-o; c = ln(np.where((xr-fin_le(z)) < .34, t, 9.), .012, .7)
        sl = lambda x0, z0, hx, hz, k_, q=.03: box(xr-x0-(z-z0)*k_, z-z0, hx, hz, q)
        c = ln(sl(48.95, 7.50, .30, .42, .75), .018, .85); c = ln(np.where(np.abs(z-7.5) < .42, np.where(np.abs(xr-48.95-(z-7.5)*.75) < .30, z-7.5+(xr-48.95)*.35, 9.), 9.), .014, .7)      # slanted double cover under the serial
        for xx in (47.36, 48.08, 48.76): c = ln(sl(xx, 6.90, .28 if xx < 48.5 else .22, .12, .75), .020, .9)
        for xx, zz, hx, hz in ((47.16, 6.52, .24, .15), (47.92, 6.50, .27, .15), (48.62, 6.45, .21, .15), (49.22, 6.30, .13, .20)): c = ln(box(xr-xx, z-zz, hx, hz, .12), .020, .9)
        for x0, z0, x1, z1 in ((46.75, 6.95, 46.20, 7.05+.35), (50.2, 9.05, 49.75, 8.75)): c = ln(seg(xr, z, (x0, z0), (x1, z1)), .014, .6)
    (xa, za), (xb, zb), w = FIN_STRIP; l = math.hypot(xb-xa, zb-za); ux, uz = (xb-xa)/l, (zb-za)/l; al = (xr-xa)*ux+(z-za)*uz; ac = (xr-xa)*uz-(z-za)*ux; j = (al/l*3) % 1; d = np.maximum(np.abs(ac)-w/2, np.maximum(-al, al-l)); e = on*soft(-d, px)*(np.minimum(j, 1-j)*l/3 > .012); c = mix(c, CREAM, e); mk |= e > .3
    c = mix(c, (30, 32, 34), stroke((xr-hinge(z))*.85, .026, px)*on*(z > 6.6)*(z < 12.3)*.9)
    if rud: c = mix(c, (38, 40, 43), stroke((xr-fin_line(z, 'rudder_second_hinge'))*.88, .022, px)*on*(z > 6.66)*(z < 12.3)*.8); c = mix(c, (30, 32, 34), on*stroke(z-L.FIN['rudder_split_z'], .022, px)*.9)
    # white band round the fin top with thin black edges, slanted TRAVIS, three chevrons, bear
    a, b = BAND; e = skin*soft(np.minimum(z-a, b-z), px); c = mix(c, (218, 219, 216), e); c = mix(c, BLACK, skin*np.maximum(stroke(z-a, .030, px), stroke(z-b, .030, px))); mk |= e > .3
    for x0 in (50.92, 51.04, 51.15): t = np.abs(z-(a+b)/2)*.42; d = np.maximum(np.abs(xr-x0-t)-.024, np.abs(z-(a+b)/2)-.145); c = mix(c, BLACK, on*soft(-d, px))
    for s in (1, -1):
        f_ = fn*on[:, None]; S_ = lambda x: Stencil((L.X(x), s*.13, (a+b)/2), (0, s, 0), (-s, 0, 0)); c = put(c, mk, S_(52.45), P, f_, A['travis'], 1.12, .255, px, BLACK, .96); m = A['bear'] if s > 0 else A['bear'][:, ::-1]; c = put(c, mk, S_(53.42), P, f_, m, .46, .285, px, BROWN, 1.)
    return c


def paint_shelf(c, P, fn, k, px):
    """fin foot behind the hinge: small dark triangles on the banjo"""
    xr = L.NOSE_X-P[:, 0]; z = P[:, 2]; on = (np.abs(fn[:, 1]) > .4) & (k == S.SKIN)
    for x, h, q in ((50.30, 5.47, .07), (49.70, 3.42, .08), (52.60, 5.42, .14)): d = np.maximum(np.abs(z-h)-.6*q*np.clip((xr-x+q)/(2*q), 0, 1), np.abs(xr-x)-q); c = mix(c, (30, 32, 34), on*soft(-d, px)*.95)
    return c


def paint_cowl2(c, n, P, fn, k, px, mk):
    """banjo of engine 2: bare lip, joints, covers (takeoff_left_2024a.jpg, tail_79-1951_c.jpg)"""
    xr = L.NOSE_X-P[:, 0]; z = P[:, 2]; ay = np.abs(P[:, 1]); skin = k == S.SKIN; on = skin & (np.abs(fn[:, 1]) > .3)
    if n == 'kc10_tail_cowl':
        e = skin*soft(42.15-xr, px); c = mix(c, C[S.METAL], e); mk |= e > .5; c = mix(c, LINE, skin*stroke(xr-42.16, .016, px)*.7)
        for h in (5.87, 5.27, 4.58, 3.97): c = mix(c, LINE, on*stroke(np.hypot(xr-42.62, z-h)-.16, .018, px)*.9)
        for x in (45.0, 48.95): c = mix(c, LINE, skin*stroke(xr-x, .024, px))
        c = mix(c, LINE, skin*stroke(xr-51.0, .016, px)*.7)
        for p, q in (((46.55, 6.0), (45.5, 3.3)), ((47.25, 6.0), (46.35, 3.3)), ((48.30, 5.9), (48.02, 3.1)), ((48.45, 5.9), (48.17, 3.1))): c = mix(c, LINE, on*stroke(seg(xr, z, p, q), .020, px)*.95)
        for h in (5.35, 4.15): c = mix(c, LINE, on*(xr > 45)*(xr < 48.95)*stroke(z-h-(xr-47)*-.03, .018, px)*.85)
        c = mix(c, LINE, on*stroke(box(xr-48.02-(z-5.55)*.1, z-5.45, .24, .26, .03), .016, px)*.85); c = mix(c, LINE, on*stroke(box(xr-47.95-(z-4.6)*.1, z-4.60, .22, .22, .03), .014, px)*.7)
    return paint_shelf(c, P, fn, k, px)


def paint_core2(c, P, fn, k, px):
    xr = L.NOSE_X-P[:, 0]; T = S._T(); hot = k == S.HOT; t = np.clip((xr-53.9)/1.4, 0, 1); c = np.where(hot[:, None], (np.array((112, 92, 74))*(1-t)[:, None]+np.array((74, 60, 50))*t[:, None])/255, c); skin = k == S.SKIN
    c = np.where((k == S.METAL)[:, None], np.array((158, 154, 148))/255, c)
    for x in (52.9, 53.45, 54.0): c = mix(c, LINE, skin*stroke(xr-x, .014, px)*.7)
    return mix(c, BRONZE, (k == S.METAL)*soft(.03-np.abs(xr-54.30), px)*.6)


def paint_stab(c, n, P, fn, k, px, mk):
    import part_tail as T
    xr = L.NOSE_X-P[:, 0]; ay = np.abs(P[:, 1]); y = np.linspace(.6, 10.8, 140); hx = T.elevator_x(ay); le = np.interp(ay, y, [T.stab_edges(v)[0] for v in y]); on = k == S.SKIN
    if 'stab' in n: d = xr-le; c = mix(c, LINE, on*stroke(d*.8-.24, .012, px)*(ay > 1.9)*(ay < 10.5)*.55)
    c = mix(c, (30, 32, 34), on*stroke((xr-hx)*.88, .024, px)*(ay < 10.3)*.9)
    if 'elevator' in n: c = mix(c, (34, 36, 38), on*stroke(ay-5.44, .020, px)*.9)
    return c


def paint_boom_tail(c, P, fn, px, mk):
    """H tail of the boom: outer fin faces gray, inner faces and the flat surface black (ramp_rear_left_2012.jpg, boom_tail_open_travis.jpg)"""
    y = P[:, 1]; z = P[:, 2]; ay = np.abs(y); out = fn[:, 1]*np.sign(y); inner = (out < -.25) & (ay > .8); flat = (ay < 1.12) & ((np.abs(fn[:, 2]) > .6)); c[inner | flat] = np.array(BLACK)/255; mk |= inner; return c


def paint_boom(c, P, fn, k, px, mk):
    xr = L.NOSE_X-P[:, 0]; skin = k == S.SKIN; e = skin*soft(xr-55.30, px); c = mix(c, BLACK, e); mk |= e > .3                 # black rim of the mouth
    for x, a in ((45.8, .8), (48.6, .7), (51.2, .8), (53.75, .7)): c = mix(c, LINE, skin*stroke(xr-x, .016, px)*a)
    return c


def paint_operator(c, P, fn, k, px, mk, pane):
    """operator's tub: orange stripe runs onto it, white plates round the side windows, pale window frame"""
    xr = L.NOSE_X-P[:, 0]; skin = k == S.SKIN; i = np.nonzero(skin & (xr > 39.2))[0]; d = np.array([pane.find_nearest(Vector(q))[3] for q in P[i]]) if len(i) else np.zeros(0); c[i] = mix(c[i], np.array((196, 198, 196)), soft(.075-d, px[i])*.9*(xr[i] < 40.95)); c[i] = mix(c[i], (160, 164, 166), soft(.05-d, px[i])*.8*(xr[i] >= 40.95)); return belly(c, P, fn, skin, px, mk)


# ------------------------------------------------------------------ wing
_we = None
def wing_f(P):
    """chord fraction and chord of each point, from the wing's own edges"""
    global _we
    import part_wing as W
    if _we is None: ys = np.linspace(2.4, 25.19, 200); _we = ys, np.array([W.edges(float(v)) for v in ys])
    ys, e = _we; ay = np.abs(P[:, 1]); xr = L.NOSE_X-P[:, 0]; le, te = np.interp(ay, ys, e[:, 0]), np.interp(ay, ys, e[:, 1]); return (xr-le)/(te-le), te-le


def front(ay, up):
    """station of the front edge of the movable surface at |y|, on the lower or upper skin"""
    import part_wing as W
    out = np.zeros(len(ay))
    for nm, lo in (('flapIn', 0), ('aileronIn', 7.343), ('flapOut', 9.43), ('aileronOut', 17.94)): x0, x1 = (W.front_x(nm, y_, not up) for y_ in (lo, 25.)); m = ay >= lo; out[m] = (x0+(x1-x0)*(ay-lo)/(25.-lo))[m]
    return out


def wing_stencil(x, y, up, deg=WING_DEG):
    import part_wing as W
    s = 1 if y > 0 else -1; ay = abs(y); Z = lambda q: W.wing_surface_z(L.X(x), q, bool(up)); a = math.radians(deg); zy = (Z(ay+.8)-Z(ay-.8))/1.6
    zx = (W.wing_surface_z(L.X(x)+.4, ay, bool(up))-W.wing_surface_z(L.X(x)-.4, ay, bool(up)))/.8; n = np.array((-zx, -s*zy, 1.))*(1 if up else -1); r = np.array((-math.sin(a), s*math.cos(a), 0.))      # outboard, drifting aft
    if np.cross(n, r)[0] < 0: r = -r                               # star tops point forward on every surface
    return Stencil((L.X(x), y, Z(ay)), n, r)


def paint_wing(c, n, P, fn, k, px, mk, A):
    import part_wing as W
    ay = np.abs(P[:, 1]); xr = L.NOSE_X-P[:, 0]; f, ch = wing_f(P); low = fn[:, 2] < -.15; up = fn[:, 2] > .15; skin = k == S.SKIN; sd = 'L' if 'L' in n[-2:] else 'R'
    if 'fairings' in n: return c
    if 'panel' in n:
        (a0, a1), (b0, b1) = L.SLATS['inner_y'], L.SLATS['outer_y']; span = (ay > a0) & (ay < a1) | (ay > b0) & (ay < b1); d = np.where(up, f-SLAT_C, f-.035)*ch*.82; c = mix(c, (40, 43, 46), skin*stroke(d, .020, px)*span*.85)
        for q in (a0, a1, b0, *L.SLATS['joints_y'], b1): c = mix(c, LINE, skin*stroke(ay-q, .018, px)*(d < 0)*.85)
        q = Stencil((L.X(21.3), (1 if sd == 'L' else -1)*2.95, -1.0), (.82, (1 if sd == 'L' else -1)*.57, 0), (0, 1, 0)); i = np.nonzero(skin & (np.abs(P[:, 2]+1.0) < .4) & (xr < 22.) & (ay < 3.4))[0]
        if len(i): a, b = q.uv(P[i]); d = np.hypot(a, b)-.12; c[i] = mix(c[i], (48, 52, 56), soft(.025-d, px[i])); c[i] = mix(c[i], (206, 210, 210), soft(-d, px[i]))      # landing light in the root leading edge
        for u in (0, 1):
            if (sd, u) in STAR_WING:
                y0, fr, w, al = STAR_WING[sd, u]; e = W.edges(y0); c = put(c, mk, wing_stencil(e[0]+fr*(e[1]-e[0]), y0*(1 if sd == 'L' else -1), u), P, fn*skin[:, None], A['star'], w, w*.52, px, MARK, al, say='star '+('over ' if u else 'under ')+sd)
        ff = front(ay, True)
        for a, b, J in SPOILERS:                                   # spoilers: hinge line in front, joints
            on = up & skin & (ay > a) & (ay < b); c = mix(c, LINE, on*stroke((xr-ff+.95)*.9, .018, px)*.85)
            for q in (a, b, *J): c = mix(c, LINE, (up & skin)*stroke(ay-q, .016, px)*(xr > ff-.95)*(xr < ff)*.8)
        for yy in (4.8, 12.6): s = 1 if sd == 'L' else -1; q = Stencil((L.X(float(front(np.array([yy]), True)[0])-.45), yy*s, 0), (0, 0, 1), (0, -1, 0)); c = put(c, mk, q, P, fn*(up & skin)[:, None], A['nostep'], .50, .08, px, MARK, .5)
        # walkway line at the root (dashed), tip: position light at the front corner, bare corner cap, dark and white end pieces
        w_ = up & skin; c = mix(c, BLACK, w_*stroke(ay-3.45-(xr-23)*.02, .035, px)*(xr > 23.2)*(xr < 30.8)*(((xr/.5) % 1) < .7)*.75)
        t = skin & (ay > 24.86); c = mix(c, BARE, t*soft(39.35-xr, px)*soft(ay-24.88, px)); c = mix(c, REDP if sd == 'L' else (30, 120, 70), t*soft(ay-25.04, px)*soft(39.16-xr, px)); s_ = skin & (np.abs(fn[:, 1]) > .55) & (ay > 25.1); c = mix(c, (214, 215, 212), s_*(xr > 40.9)*(xr < 41.25)*1.); c = mix(c, BLACK, s_*(xr > 41.25)*1.)
    if 'panel' in n or 'aileronOut' in n:
        ff = front(ay, False)
        for y0, f0 in RED_LINES: e = (low & skin)*soft(.028-np.abs(ay-y0), px)*(f > f0)*(xr < ff-.02); c = mix(c, REDP, e*.85); mk |= e > .3
    return c


# ------------------------------------------------------------------ engines
# white spiral on the spinner, so that one can SEE the fan turn (stages/add_motion.py). NOT on the real aircraft: the photos of 87-0119 (our paint) and front_spangdahlem show plain dark spinners. It is the usual airliner mark.
# from radius, to radius (m), turns, width at the inner and outer end (m). None = plain black as in the photos
SPIRAL = (.035, .340, 1.0, .026, .056)
def spiral(s, u, v, r, px):
    """share of white, 0..1. Angles about the engine axis; the line trails the turn: seen from behind the fan runs clockwise, u = left, v = up, so the angle atan2(v, u) grows with time and falls with the radius"""
    if SPIRAL is None: return np.zeros(len(r))
    r0, r1, n, w0, w1 = SPIRAL; t = np.clip((r-r0)/(r1-r0), 0, 1); q = (np.arctan2(v, u)/(2*np.pi)+n*t) % 1; q = np.minimum(q, 1-q)*2*np.pi*r; g = 2*np.pi*r*n/(r1-r0)
    return soft((w0+(w1-w0)*t)/2-q/np.hypot(1, g), px)*soft(r-r0, px)*soft(r1-r, px)      # q = distance along the circle; / hypot = square to the slanted line


def paint_engine(c, n, P, fn, k, px, mk, A):
    import part_engines as E
    s, u, v = S.engine_st(n, P); num = int(n.split('_')[2]); sd = 1 if num == 1 else -1; r = np.hypot(u, v); nr = (fn[:, 1]*u+fn[:, 2]*v)/np.maximum(r, 1e-6); inn = nr < 0; skin = k == S.SKIN; xr = L.NOSE_X-P[:, 0]; z = P[:, 2]-L.ENGINE['flex']
    if '_cowl' in n:
        e = skin*soft(.32-s, px)*(r < 1.6); c = mix(c, C[S.METAL], e); mk |= e > .3; c = mix(c, LINE, skin*stroke(s-.33, .014, px)*.7); out = skin & ~inn
        c = mix(c, (78, 84, 89), out*soft(-box(s-2.0, np.abs(np.arctan2(u, -v))*1.4-.62, .34, .16, .04), px)*.0)
        q = Stencil((L.X(E.EX*0+22.45), sd*(L.ENGINE['y']+1.33), -2.75+L.ENGINE['flex']), (0, sd, -.1), (-sd, 0, 0)); c = put(c, mk, q, P, fn, A['warn_eng'], .42, .13, px, MARK, .8)
        c = mix(c, REDP, out*(u*sd > .3)*soft(-np.maximum(np.abs(xr-22.05)-.018, np.abs(z+2.75)-.40), px)*.0)
        c = mix(c, (44, 47, 50), out*(u*sd > .2)*soft(-(np.hypot((xr-22.9)/.09, (z+1.77)/.05)-1)*.05, px))
    elif '_core' in n:
        hot = k == S.HOT; m = (k == S.METAL) & ~inn; c = np.where(m[:, None], np.array((150, 146, 140))/255, c); c = mix(c, (112, 104, 94), m*soft(.03-np.abs(s-E.S_RING), px)); c = mix(c, LINE, skin*stroke(s-4.5, .014, px)*.7)
        d = box(xr-24.975, z+1.95, .325, .16, .02); e = skin*(u < -.2)*soft(-d, px); slat = np.abs(((xr-24.65)/.081) % 1-.5) < .32; c = mix(c, (30, 31, 33), e*np.where(slat, .95, .15))      # louvers, right-hand side of each engine
    elif 'fan_dark' in n:                                          # black spinner, dark blades, brown plug
        hot = k == S.HOT; t = np.clip((s-6.1)/1., 0, 1); c = np.where(hot[:, None], (np.array((112, 92, 74))*(1-t)[:, None]+np.array((74, 60, 50))*t[:, None])/255, c); c = np.where(((s < 2.2) & ~hot)[:, None], np.array((58, 60, 63))/255, c); sp = (s < 1.75) & (r < L.ENGINE['spinner_d']/2+.02); c = np.where(sp[:, None], np.array((26, 27, 29))/255, c); c = mix(c, C[S.WHITE], spiral(s, u, v, r, px)*sp)
    elif 'pylon' in n:
        h = np.interp(s, [q[0] for q in E.PY_SEAM], [q[1] for q in E.PY_SEAM]); m = skin & (s > E.PY_SEAM[0][0]) & (s < E.PY_SEAM[-1][0]) & (v < h); c = mix(c, (134, 122, 104), m*1.); mk |= m; c = mix(c, LINE, skin*stroke(v-h, .014, px)*(s > 5.87)*(s < 8.36)*.8)
        d = box(xr-24.975, z+1.30, .325, .11, .02); e = skin*(fn[:, 1] < -.5)*soft(-d, px); slat = np.abs(((xr-24.65)/.081) % 1-.5) < .32; c = mix(c, (30, 31, 33), e*np.where(slat, .95, .15))
    return c


# ------------------------------------------------------------------ gear (P = position with the gear down)
def wheels(p):
    """[(center, axle direction, radius, half width)] of a tire object, by shell"""
    sh = p.shells(); out = []
    for q in np.unique(sh):
        m = np.nonzero(sh == q)[0]; w = p.fa[m]; c = (p.fc[m]*w[:, None]).sum(0)/w.sum(); d = p.fc[m]-c; _, E = np.linalg.eigh((d*w[:, None]).T@d); a = E[:, 0]; v = p.V[np.unique(p.tv[np.isin(p.tf, m)])]-c; h = np.abs(v@a); out.append((c, a, np.linalg.norm(v-(v@a)[:, None]*a, axis=1).max(), h.max()))
    return out


def paint_gear(c, n, P, fn, k, px, W):
    if not W: return c
    D = np.stack([np.linalg.norm(P-q[0], axis=1) for q in W]); j = np.argmin(D, 0); cc, ax, R, hw = (np.stack([np.atleast_1d(q[i]) for q in W])[j] for i in range(4)); R, hw = R[:, 0], hw[:, 0]; d = P-cc; lat = (d*ax).sum(1); rv = d-lat[:, None]*ax; r = np.linalg.norm(rv, axis=1)
    if '_tire' in n:
        for q in (-.55, -.2, .2, .55): c = mix(c, (13, 13, 14), (r > R-.03)*stroke(lat-q*hw, .014, px))
        c = mix(c, (52, 51, 50), (r > R-.03)*.4); return mix(c, (48, 47, 46), .5*stroke(r-R*.80, .012, px))
    e1 = np.cross(ax, (.37, .11, .92)); e1 /= np.linalg.norm(e1, axis=1)[:, None]; e2 = np.cross(ax, e1); th = np.arctan2((rv*e2).sum(1), (rv*e1).sum(1)); rim = R*.54; hub = (r < rim+.01) & (np.abs((fn*ax).sum(1)) > .3) & (np.abs(lat) < hw+.05); a = (th*9/(2*np.pi)) % 1-.5
    c = mix(c, (40, 41, 42), hub*soft(-(np.hypot(a*2*np.pi/9*rim*.66, r-rim*.66)-.10*rim), px)); c = mix(c, (150, 152, 150), hub*stroke(r-rim*.92, .012, px)*.8); return mix(c, (124, 126, 125), hub*(r < rim*.34)*.5)


def main():
    out = S.opt('--out'); os.makedirs(os.path.join(out, 'base'), exist_ok=True); vis = S.visual(); S.frame(200); down = {o.name: S.Part(o) for o in vis if o.name.startswith('kc10_gear')}
    W = {q: wheels(p) for n, p in down.items() for q in ('N', 'C', 'L', 'R') if n == f'kc10_gear_tire{q}_dark'}
    S.frame(100); parts = [S.Part(o) for o in vis]; S.materials(parts); cls = S.classify(parts); A = masks(); S.say('classified')
    f = S.opt('--fin-picture'); g = S.opt('--fin-picture-right'); ta = None
    for q in (f, g):
        if q and not os.path.exists(q): S.die('no such picture: '+q)
    if f: a = S.load_png(os.path.abspath(f)); ta = {1: a, -1: S.load_png(os.path.abspath(g)) if g else a[:, ::-1]}
    st = {}; by = {p.name: p for p in parts}; trees = {n: by[n].bvh() for n in {m[1] for m in MARKS}}; glass = by['kc10_fuselage_glass_dark'].bvh(); pane = by['kc10_fuselage_operator_glass_dark'].bvh()
    for n, ob, xr, z, w, h, sd, al in MARKS:
        for s in (1, -1):
            if not sd or s == sd: st.setdefault(ob, []).append((n, w, h, Stencil.side(trees[ob], xr, z, s, w, h), s, al))
    for key, cfg in S.SETS.items():
        size = round(cfg['size']*S.scale()); mine = [p for p in parts if S.set_of(p.name) == key]; R = S.Raster(mine, size); col = np.zeros((len(R.pix), 3), np.float32); marks = np.zeros(len(R.pix), bool); S.say(key, 'raster', len(R.pix))
        for p, m, t, w in R.slices():
            P = R.pos(p, t, w); f = p.tf[t]; k = cls[p.name]['kind'][f]; fn = p.tn[t]; a, b, *_ = p.singular(p.uv()); px = 1/(np.sqrt(a*b)*size)[t]; c = np.array([C[i] for i in range(13)], float)[k]/255; mk = np.zeros(len(P), bool); n = p.name; g = cls[n]['gap']
            if g is not None: c *= np.where(k == S.WELL, np.interp((np.minimum(g, 3.)[p.tv[t]]*w).sum(1), (.15, 1.2), (1., .32)), 1.)[:, None]      # bays get darker with depth: the 1 cm door gaps look straight into them
            c[S.in_gap(cls[n], p, t, w, k)] = np.array(GAP_COL)/255; skin = k == S.SKIN
            if n == 'kc10_fuselage_body': c = paint_body(c, P, fn, k, px, mk, A, glass); c = put(c, mk, Stencil((L.X(2.0), 0, 2.0), (.45, 0, 1), (0, 1, 0)), P, fn*skin[:, None], A['crown'], .56, .135, px, (226, 226, 222), .95, say='crown serial')
            elif n == 'kc10_fuselage_antennas_dark': c = paint_director(c, P, fn, px, mk, A)
            elif n == 'kc10_fuselage_hose_collar': c = mix(c, (88, 94, 99), skin*.8)
            elif n == 'kc10_fuselage_operator': c = paint_operator(c, P, fn, k, px, mk, pane)
            elif n == 'kc10_fuselage_boom': c = paint_boom(c, P, fn, k, px, mk)
            elif n == 'kc10_fuselage_boom_tail': c = paint_boom_tail(c, P, fn, px, mk)
            elif S.is_door(n):
                o = cls[n]['outer'][f]; c = belly(c, P, fn, o, px, mk)
                if 'doorM' in n: c = paint_wing(c, n, P, fn, np.where(o, S.SKIN, S.WELL), px, mk, A)
                if 'doorNA' in n and o.any(): s = 1 if n.endswith('L') else -1; q0, q1 = P[o].min(0), P[o].max(0); wd = min(.80*(q1[0]-q0[0]), .8); c = put(c, mk, Stencil((q0+q1)/2, (0, s*.25, -1), (-s, 0, 0)), P, fn*o[:, None], A['no0119'], wd, wd*.40, px, MARK, .95, say='0119 '+n[-1])
            elif n in ('kc10_tail_fin', 'kc10_tail_rudderlower', 'kc10_tail_rudderupper'): c = paint_fin(c, n, P, fn, k, px, mk, A); c = paint_shelf(c, P, fn, k, px)
            elif 'tail_stab' in n or 'tail_elevator' in n: c = paint_stab(c, n, P, fn, k, px, mk)
            elif n in ('kc10_tail_cowl', 'kc10_tail_pylon'): c = paint_cowl2(c, n, P, fn, k, px, mk)
            elif n == 'kc10_tail_core': c = paint_core2(c, P, fn, k, px)
            elif n == 'kc10_tail_engine_dark': c = np.where((np.hypot(P[:, 1], P[:, 2]-L.TAIL_ENGINE['axis_z']) < .40)[:, None] & (k == S.DARK)[:, None], np.array((26, 27, 29))/255, c)
            elif n.startswith('kc10_wing') and '_dark' not in n or S.is_wingdoor(n) and 'legdoor' not in n: c = paint_wing(c, n, P, fn, k, px, mk, A)
            elif n.startswith('kc10_engines'): c = paint_engine(c, n, P, fn, k, px, mk, A)
            elif n.startswith('kc10_gear') and not S.is_wingdoor(n): d = down[n]; g_ = n.replace('_dark', '')[len('kc10_gear_'):]; q = g_.replace('_low', '').replace('_up', '')[-1]; c = paint_gear(c, n, R.pos(d, t, w), d.tn[t], k, px, W.get(q) if ('tire' in n or 'bogie' in n or n.endswith(('strutN', 'strutC'))) else None)
            for art, wd, ht, q, s, al in st.get(n, ()): c = put(c, mk, q, P, fn, A[art], wd, ht, px, MARK, al, say=art+(' left' if s > 0 else ' right'))
            if n in ('kc10_tail_fin', 'kc10_tail_rudderlower', 'kc10_tail_rudderupper'):
                for s in (1, -1):
                    i = np.nonzero(fn[:, 1]*s > .5)[0]; xf, zf, wf, hf = FLAG; u, v = (L.NOSE_X-P[i, 0]-xf)/wf+.5, (P[i, 2]-zf)/hf+.5; j = (u > 0) & (u < 1) & (v > 0) & (v < 1); e = np.median(px)/4; c[i[j]] = sum(flag_color(np.clip(u[j]+a*e/wf, 0, .9999), np.clip(v[j]+b*e/hf, 0, .9999)) for a in (-1, 1) for b in (-1, 1))/4/255; mk[i[j]] = True      # union toward the nose on both sides
                    if ta:
                        a = ta[s]; h = FIN_PICTURE['h']; wd = h*a.shape[1]/a.shape[0]; q = Stencil((L.X(FIN_PICTURE['xr']), .14*s, FIN_PICTURE['z']), (0, s, 0), (-s, 0, 0)); i = q.near(P, fn, wd, h)
                        if not len(i): continue
                        u, v = q.uv(P[i]); tt = np.median(px[i]); al = sample(a[..., 3], u, v, wd, h, tt)
                        for j in range(3): c[i, j] = c[i, j]*(1-al)+sample(a[..., j]*a[..., 3], u, v, wd, h, tt)
                        mk[i] |= al > .3; S.say('fin picture', n, 'left' if s > 0 else 'right', '%.2f x %.2f m, z %.2f to %.2f, texels/m %.0f, %.1f %% of the picture on this part' % (wd, h, FIN_PICTURE['z']-h/2, FIN_PICTURE['z']+h/2, 1/tt, 100*(al*px[i]**2*(fn[i]@q.n)).sum()/(a[..., 3].mean()*wd*h)))
            col[m] = c; marks[m] = mk
        np.save(os.path.join(out, 'base', f'mark_{key}.npy'), marks); src = S.grow(R.own, size, 16); inv = np.zeros(size*size, np.int32); inv[R.pix] = np.arange(len(R.pix)); bg = np.array(C[S.SKIN], np.float32)/255
        img = np.where((src >= 0)[:, None], col[inv[src]], bg); im = S.save_png(os.path.join(out, 'base', cfg['img']+'.png'), cfg['img'], img, size); im.filepath_raw = os.path.join(out, cfg['img']+'.png'); im.save(); S.base_node(key).image = im; S.say(key, 'painted')
    S.save_blend(out); S.say('PAINT done')


if __name__ == '__main__':
    try: main()
    except Exception: import traceback; traceback.print_exc(); S.die('paint_kc10 failed')
