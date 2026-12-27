# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, surface stage 3: panel lines, rivet rows, soot, grime, ambient occlusion into the base color; normal maps; RoughMet maps.
blender -b DIR/kc10_painted.blend -P stages/detail_kc10.py -- --out DIR [--scale 1] [--gpu] [--ao-samples 96] [--reuse-ao]
Reads DIR/base/ (paint_kc10.py, same --scale), writes DIR/<image>.png, DIR/kc10a[_wing|_eng]_nm.png (tangent space, DirectX: green DOWN),
DIR/..._roughmet.png (R = AO, G = roughness, B = metallic), adds the nodes NM and ROUGHMET to each material, saves the blend. May be repeated.
No faded paint; panel lines and rivets a little stronger than life, brown grime where the photos taken by receivers show it."""
import sys, os, math
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import bpy
import surf_kc10 as S, paint_kc10 as P_
from paint_kc10 import stroke, soft, box
L = S.L

LINE = .011; INK, INK_FAST = .28, .14                              # panel line width, m; how much a line / a rivet darkens the paint
DEEP = .0050                                                       # m, groove depth in the normal map, rivets half of it
TINT = np.array((.86, 1.0, 1.10), np.float32)                      # stains are brown: how strongly they darken R, G, B
AO_REACH, AO_INK, AO_RES = 1.0, .26, 1024                          # m; darkening of the base color at full occlusion
# ---- fuselage, stations aft of the nose. 32.90 and the lap at z 1.70 measured (takeoff_left_2024a.jpg, 87-0119_c.jpg); fairing seams measured; the others estimated from the same photos
JOINTS = ((9.60, .7), (13.75, .6), (18.6, .5), (24.1, .5), (28.0, .5), (32.90, 1.), (37.6, .5), (40.5, .7), (45.3, .7), (48.0, .5))
FAIR = (20.4, 21.4, 23.6, 26.0, 33.2, 35.6, 36.3, 36.95, 38.25, 39.3)      # seams of the wing-body fairing, z below -.75
FRAME0, FRAME_P = 2.60, .508                                       # frame pitch 20 in [DC-10]
LAPS = ((1.70, 5.6, 41.0, .85), (0.33, 9.6, 41.0, .35), (-1.0, 9.6, 20.2, .45), (-2.05, 6.0, 20.2, .35))      # z, from, to, strength
BELLY = [(4.4, 0, .8, .5), (10.7, 1.15, .7, .5), (12.6, 1.15, .7, .5), (13.4, 0, .9, .6), (19.0, 1.7, .8, .5), (24.6, 1.5, .9, .6), (26.6, 1.5, .9, .6), (34.0, 1.3, .8, .6), (36.6, .75, .6, .45), (46.6, .9, .8, .5), (49.3, .55, .6, .4)]      # panels: x, |y|, length, width (estimated)
SIDE_P = [(10.9, -1.45, .8, .5), (12.6, -1.45, .8, .5), (16.4, -1.2, .7, .5), (19.0, -1.75, .6, .45), (40.2, -.75, .7, .45), (44.0, .10, .7, .5), (46.7, .30, .6, .45), (49.9, .55, .8, .6)]      # x, z, length, height, both sides (estimated)
SPAR = (.15, .60); RIBS = (4.6, 6.3, 8.2, 10.4, 12.6, 14.9, 17.2, 19.4, 21.6, 23.6); TANK_Y = np.arange(9.9, 24.0, 1.27)


def dots(along, across, pitch, r, px): a = (along/pitch-np.floor(along/pitch)-.5)*pitch; return np.clip((r-np.hypot(a, across))/px+.5, 0, 1)*np.minimum(1, (2*r/px)**2)


def noise(P, scale, seed=0):
    """value noise 0..1, in chunks on a few threads (10 million texels)"""
    if len(P) > 300000:
        with ThreadPoolExecutor(6) as ex: return np.concatenate(list(ex.map(lambda c: noise(c, scale, seed), np.array_split(P, len(P)//150000))))
    q = P/np.array(scale)+seed*17.3; i = np.floor(q).astype(np.int64); f = q-i; f = f*f*(3-2*f); out = 0
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                h = ((i[:, 0]+dx)*73856093) ^ ((i[:, 1]+dy)*19349663) ^ ((i[:, 2]+dz)*83492791); h = (h ^ (h >> 13))*1274126177; h = ((h ^ (h >> 16)) & 0xFFFF)/65535.
                out = out+h*np.where(dx, f[:, 0], 1-f[:, 0])*np.where(dy, f[:, 1], 1-f[:, 1])*np.where(dz, f[:, 2], 1-f[:, 2])
    return out


def lines(name, P, fn, k, px, outer):
    """-> panel line, rivet, stain (0..1) per texel"""
    n = len(P); ln, fa, st = np.zeros(n), np.zeros(n), np.zeros(n); x, y, z = P.T; xr = L.NOSE_X-x; ay = np.abs(y); skin = k == S.SKIN
    def add(d, a=1., w=LINE): np.maximum(ln, stroke(d, w, px)*a, out=ln)
    def row(al, ac, a=1., pitch=.10): np.maximum(fa, dots(al, ac, pitch, .0065, px)*a, out=fa)
    def panel(d, a, al): add(d, a); row(al, d+.030, a*.7, .09)
    def stain(v): np.maximum(st, v, out=st)
    ramp = lambda a, b, c_: np.clip((xr-a)/(b-a), 0, 1)*np.clip((c_-xr)/(c_-b), 0, 1)
    if name == 'kc10_fuselage_body' or S.is_door(name):
        if S.is_door(name): skin = outer
        slope = np.sqrt(np.maximum(1-fn[:, 0]**2, .2)); body = name == 'kc10_fuselage_body'; arc = np.arctan2(z, y)*3.0; down = np.clip((-fn[:, 2]-.35)*2, 0, 1); fair = (xr > 20.2) & (xr < 40.2) & (z < -.75)
        for f, a in JOINTS: d = (xr-f)/slope; e = a*~fair; add(d, e); row(arc, d+.03, e*.8, .09); row(arc, d-.03, e*.8, .09)
        for f in FAIR: d = (xr-f)/slope; add(d, .8*fair); row(np.where(np.abs(fn[:, 2]) > .6, y, z), d-.03, .7*fair, .09)
        j = np.round((xr-FRAME0)/FRAME_P); d = (xr-FRAME0-j*FRAME_P)/slope; aft = np.clip((xr-41)/3, 0, 1); row(arc, d, (.24+.35*aft)*(xr > 3.8)*(xr < 50)*~fair, .10); add(d, .10*aft*(xr < 50), .010)
        for zz, a, b, q in LAPS: e = (xr > a)*(xr < b)*(np.abs(fn[:, 1]) > .3)*~fair; add(z-zz, q*e); row(xr, z-zz-.03, .7*q*e, .09)
        for bx, by, l, w in BELLY: q = (fn[:, 2] < -.6) & (np.abs(xr-bx) < l) & (ay < by+w); e = np.where(q, box(xr-bx, ay-by if by else y, l/2, w/2, .06), 9.); panel(e, .7, np.where(np.abs(np.abs(xr-bx)-l/2) < .05, y, xr))
        for bx, bz, l, w in SIDE_P: q = (np.abs(fn[:, 1]) > .4) & (np.abs(xr-bx) < l) & (np.abs(z-bz) < w); e = np.where(q, box(xr-bx, z-bz, l/2, w/2, .06), 9.); panel(e, .6, np.where(np.abs(np.abs(xr-bx)-l/2) < .05, z, xr))
        # grime along the airflow: behind the wells, in the fairing creases, along the center line aft of the operator's window, behind the power unit exhaust
        g = noise(P, (3.0, .08, .22), 4)*.6+noise(P, (1.1, .04, .12), 5)*.4; stain(.42*ramp(28.6, 29.6, 39.)*down*np.clip((2.6-ay)/1.6, 0, 1)*g); stain(.24*ramp(5.4, 6.0, 13.)*down*np.clip((.95-ay)/.4, 0, 1)*g)
        stain(.16*down*np.clip((xr-14)/3, 0, 1)*np.clip((50-xr)/12, 0, 1)*g); stain(.56*body*np.exp(-((ay-1.05)/.30)**2)*ramp(32.5, 35.5, 43.5)*down*(g*.8+.2)); stain(.72*np.exp(-(y/.85)**2)*ramp(43.0, 44.4, 52.)*down*(g*.8+.15))
        stain(.30*body*(y < 0)*np.exp(-((y+.95)/.38)**2)*ramp(44.2, 44.5, 48.6)*down*g)                                             # dribbles behind the hose opening
        r = np.hypot((y+.82)/(.40+.10*np.clip(xr-48.4, 0, 9)), (z-.02)/(.42+.12*np.clip(xr-48.4, 0, 9))); stain(.62*body*(y < 0)*np.exp(-r**2)*np.clip((xr-48.2)/.4, 0, 1)*np.clip((52.6-xr)/3.0, 0, 1)*(noise(P, (1.4, .10, .10), 3)*.5+.5))      # soot of the power unit
        q = noise(P, (.10, .5, 1.6), 11); stain(.09*body*np.clip((q-.62)/.2, 0, 1)*np.clip(1-np.abs(xr-46.5)/3., 0, 1)*(np.abs(fn[:, 1]) > .35)*np.clip((1.9-z)/.3, 0, 1)*np.clip((z+.5)/.9, 0, 1))      # fluid runs under the tailplane
        for x0, x1, z0, z1, s, *_ in P_.DOORS[:5]: stain(.12*body*((s == 0) | (np.sign(y) == s))*np.clip((x1-xr)/.1, 0, 1)*np.clip((xr-x0)/.1, 0, 1)*np.clip((z0-z)/.04, 0, 1)*np.clip(1-(z0-z)/.8, 0, 1)*noise(P, (.06, .5, .8), 7))
        stain(.10*body*(fn[:, 2] > .4)*np.clip(1-np.abs(xr-6.2)/1.6, 0, 1)*np.clip((.5-ay)/.3, 0, 1)*noise(P, (1.4, .05, .3), 13))   # fuel wiped back from the receptacle
    elif name == 'kc10_fuselage_operator':
        for f in (39.2, 40.75): add(xr-f, .7); row(np.where(np.abs(fn[:, 2]) > .6, y, z), xr-f-.03, .8, .07)
        stain(.24*np.clip((xr-39.4)/1.2, 0, 1)*noise(P, (1.2, .05, .12), 4))
    elif name == 'kc10_fuselage_boom':
        for q in (44.6, 47.2, 49.9, 52.6): add(xr-q, .7, .010); row(np.where(np.abs(fn[:, 2]) > .6, y, z), xr-q-.03, .8, .06)
        stain(.16*np.clip((xr-49)/4, 0, 1)*noise(P, (.9, .05, .05), 4))
    elif name.startswith(('kc10_tail_fin', 'kc10_tail_rudder')):
        hx = P_.hinge(z); le = P_.fin_le(z); fix = xr < hx; fin = z > 6.66
        if name == 'kc10_tail_fin':
            for off, a in ((.62, .7), (1.75, .35)): d = (xr-hx+off)*.85; e = a*fin*(z < 12.2)*(xr > le+.5); add(d, e); row(z, d-.03, e*.8, .09)
            for zz in np.arange(7.3, 12.2, .80): row(xr, z-zz, .45*fix*(xr > le+.4), .09)
            for zz, a in ((9.22, .6), (11.30, .5)): add(z-zz, a*fix*(xr > le+.38)); row(xr, z-zz-.03, a*.7*fix*(xr > le+.38), .09)
            low = ~fin & (np.abs(fn[:, 1]) > .5)
            for q in (51.3, 52.6, 53.9): add(xr-q, .7*low); row(z, xr-q-.03, .7*low, .08)
            stain(.45*low*np.clip((xr-52.4)/1.2, 0, 1)*np.clip((5.75-z)/.7, 0, 1)*(noise(P, (.9, .1, .10), 3)*.6+.4))                  # soot over the nozzle of engine 2
        else:
            for f, a in ((P_.fin_line(z, 'rudder_second_hinge'), .5),): row(z, (xr-f)*.88-.035, a, .09); row(z, (xr-f)*.88+.035, a, .09)
            for zz in np.arange(6.95, 12.3, .62): row(xr, z-zz, .4*(xr > hx+.1), .09)
    elif name in ('kc10_tail_cowl', 'kc10_tail_pylon'):
        ang = np.arctan2(y, z-4.7)*1.40; side = np.abs(fn[:, 1]) > .3
        if name == 'kc10_tail_cowl':
            for q, a in ((42.16, .5), (45.0, 1.), (48.95, 1.), (51.0, .8)): d = xr-q; row(ang, d-.035, .9*a, .08); row(ang, d+.035, .9*a, .08); add(d, a)
            for q in (43.7, 46.3, 47.6, 50.0): row(ang, xr-q, .40, .09)
            for h in (5.35, 4.15): row(xr, z-h-.03, .6*side*(xr > 45)*(xr < 48.95), .09)
            stain(.16*(fn[:, 2] < -.3)*np.clip((xr-43)/6, 0, 1)*noise(P, (1.6, .05, .2), 9)); stain(.30*np.clip((xr-51.9)/.3, 0, 1)*noise(P, (.5, .08, .08), 3))
            stain(.09*side*np.clip((q_ := noise(P, (.09, .5, 1.3), 12))-.60, 0, .2)/.2*np.clip(1-np.abs(xr-48.9)/1.4, 0, 1))          # oil runs at the aft joint
        else:
            for q in (44.6, 46.6, 48.6): add(xr-q, .7*side); row(z, xr-q-.03, .7*side, .08)
            stain(.25*np.clip((xr-48.5)/1.6, 0, 1)*noise(P, (.9, .1, .2), 5))
    elif name == 'kc10_tail_core':
        ang = np.arctan2(y, z-4.4)*.85; row(ang, xr-52.93, .8, .07); row(ang, xr-53.42, .8, .07); q = noise(P, (.45, .22, .22), 21); stain(.22*np.clip((q-.50)/.2, 0, 1)); stain(.40*np.clip((xr-53.6)/.5, 0, 1)*(noise(P, (.5, .07, .07), 3)*.6+.4))      # patchy gray core [photos]
    elif name.startswith(('kc10_tail_stab', 'kc10_tail_elevator')):
        import part_tail as T
        q = np.linspace(.6, 10.8, 140); hx = T.elevator_x(ay); le = np.interp(ay, q, [T.stab_edges(v)[0] for v in q]); fix = xr < hx-.02
        if 'stab' in name:
            for d, a in (((xr-hx+.60)*.88, .7), ((xr-(le*.55+hx*.45))*.82, .35)): e = a*(ay > 1.9)*(ay < 10.4)*fix; add(d, e); row(y, d-.03, e*.8, .09)
            for yy in np.arange(2.3, 10.4, .85): row(xr, ay-yy, .45*fix*(xr > le+.3), .09)
            for yy, a in ((3.4, .5), (5.44, .6), (8.0, .5)): add(ay-yy, a*fix*(xr > le+.26))
            for yy in (3.0, 4.6, 6.4, 8.4): e = box(xr-hx+.29, ay-yy, .12, .16, .06); add(e, .7*(fn[:, 2] < 0))
            stain(.22*(fn[:, 2] < -.2)*np.clip((5.0-ay)/2, 0, 1)*np.clip((xr-le)/2.5, 0, 1)*noise(P, (1.6, .06, .3), 8))
        else: d = (xr-hx-.33)*.9; add(d, .35); row(y, d-.03, .45, .09); [row(xr, ay-yy, .4, .09) for yy in np.arange(1.3, 10.4, .7)]
    elif name.startswith('kc10_wing') and '_dark' not in name or S.is_wingdoor(name):
        if S.is_wingdoor(name): skin = outer
        f, ch = P_.wing_f(P); low = fn[:, 2] < -.3; up = fn[:, 2] > .3; rear = P_.front(ay, False); panel_ = 'panel' in name
        if panel_ or S.is_wingdoor(name):
            for s, a in ((SPAR[0], .6), (SPAR[1], .5)): e = a*(low | up)*(ay > 2.9)*(ay < 24.6)*(xr < rear-.1); d = (f-s)*ch; add(d, e); row(y, d-.03, e*.8, .09)
            for s in (.225, .30, .375, .45, .525): row(y, (f-s)*ch, .34*(low | up)*(ay > 2.9)*(ay < 24.6)*(xr < rear-.1), .10)      # stringer rows
            for q in RIBS: e = .45*(low | up)*(f > SPAR[0])*(f < SPAR[1]); add(ay-q, e); row(xr, ay-q-.03, e*.8, .09)
            j = np.clip(np.round((ay-TANK_Y[0])/1.27).astype(int), 0, len(TANK_Y)-1); e = np.hypot((ay-TANK_Y[j])/.24, (f-.36)*ch/.14); a = .6*low*(ay < 23.8); add((e-1)*.17, a)      # tank covers
            d = xr-rear+.72; e = low*(ay > 3.3)*(ay < 24.6); add(d, .7*e); row(y, d-.03, .6*e, .09)                               # panels ahead of the flaps
            for q in (3.6, 5.2, 7.2, 9.45, 11.3, 13.3, 15.3, 17.5, 19.6, 21.6, 22.9): add(ay-q-(xr-rear)*.45, .65*low*(xr > rear-.72)*(xr < rear))
        elif 'fairings' in name: row(xr, z*0+np.abs(fn[:, 2])-.75, .5, .08)
        else: row(y, (f-.95)*ch, .4, .09); [row(xr, ay-q, .35, .09) for q in np.arange(3.2, 24.2, .8)]
        soot = np.exp(-((ay-8.35)/.75)**2); stain(.28*soot*low*np.clip((f-.30)/.45, 0, 1)*(noise(P, (2.5, .06, .5), 6)*.55+.45)); stain(.09*low*np.clip((f-.5)/.4, 0, 1)*noise(P, (1.5, .05, .4), 8))
        stain(.18*low*np.clip(1-np.abs(ay-4.2)/2., 0, 1)*np.clip((xr-30.6)/1.2, 0, 1)*noise(P, (1.2, .06, .3), 9)); [stain(.14*np.exp(-((ay-F['y'])/.35)**2)*low*np.clip((xr-F['line'][-1][0])/1.5, 0, 1)*noise(P, (1.2, .06, .3), 10)) for F in __import__('part_wing').FAIR]
    elif '_cowl' in name:
        s, u, v = S.engine_st(name, P); out = fn[:, 1]*u+fn[:, 2]*v > 0; th = np.arctan2(u, v)*1.38
        for q, a in ((1.15, .9), (3.00, 1.)): d = s-q; add(d, a*out); row(th, d-.03, .8*a*out, .08); row(th, d+.03, .8*a*out, .08)      # 21.75, 23.60 measured
        row(th, s-2.1, .35*out, .09); add(u, .9*out*(v < 0)*(s > .35)*(s < 4.2)); row(s, np.abs(u)-.05, .6*out*(v < 0)*(s > .35)*(s < 4.2), .20)
        stain(.13*out*(v < -.6)*np.clip((s-1.2)/2.2, 0, 1)*noise(P, (1.0, .05, .2), 9)); stain(.24*out*np.clip((s-4.05)/.2, 0, 1)*noise(P, (.5, .08, .08), 3))
    elif name.startswith('kc10_engines') and '_core' in name:
        s, u, v = S.engine_st(name, P); th = np.arctan2(u, v)*.85; row(th, s-4.46, .8, .07); row(th, s-5.84, .8, .07); add(np.where(v < 0, u, 9.), .8); stain(.20*np.clip((noise(P, (.55, .25, .25), 21)-.52)/.2, 0, 1)); stain(.30*np.clip((s-5.2)/.6, 0, 1)*noise(P, (.5, .07, .07), 3))
    elif name.startswith('kc10_engines') and '_pylon' in name:
        side = np.abs(fn[:, 1]) > .4; s, u, v = S.engine_st(name, P)
        for q in (2.6, 4.2, 5.87, 8.36): add(s-q, .7*side); row(z, s-q-.03, .7*side, .08)
        stain(.40*np.clip((s-6.0)/1.4, 0, 1)*np.clip((1.05-v)/.4, 0, 1)*(noise(P, (.9, .08, .10), 3)*.6+.4))      # soot behind the core nozzle
    return ln*skin, fa*skin, st*skin


SURF = {S.PALE: (.50, 0), S.SKIN: (.50, 0), S.WELL: (.55, 0), S.DARK: (.75, 0), S.METAL: (.28, .80), S.LIGHT: (.40, 0), S.WHITE: (.45, 0), S.STEEL: (.45, .7), S.GLASS: (.08, 0), S.DUCT: (.50, 0), S.TIRE: (.90, 0), S.HOT: (.46, .55), S.RED: (.15, 0)}
def finish(name, P, fn, k, px, col):
    """roughness and metallic per texel; col = clean paint"""
    T = np.array([SURF[i] for i in range(13)]); r, m = T[k, 0].copy(), T[k, 1].copy(); xr = L.NOSE_X-P[:, 0]; skin = k == S.SKIN; r += skin*(.05*(noise(P, (1.8, .4, .4), 2)-.5))
    sat = col.max(1)-col.min(1)
    if name.endswith('_cowl'): bare = skin & (col.min(1) > .60) & (sat < .06); r[bare] = .28; m[bare] = .80              # lip rings painted light gray on the skin
    elif '_pylon' in name and 'engines' in name: hot = skin & (sat > .08); r[hot] = .42; m[hot] = .5                      # heat shield
    elif 'wing_panel' in name: bare = skin & (np.abs(P[:, 1]) > 24.88) & (xr < 39.35); r[bare] = .34; m[bare] = .6        # metal tip corner
    elif name == 'kc10_fuselage_body':
        lit = skin & (np.abs(fn[:, 1]) > .3)
        for xc, zc, hx, hz in P_.WINDOWS: r[lit & (np.abs(xr-xc) < hx) & (np.abs(P[:, 2]-zc) < hz)] = .22
        for xc, zc, q in P_.ROUND: r[lit & (np.hypot(xr-xc, P[:, 2]-zc) < q)] = .36
        r[skin & (xr < .59)] = .42; frame = skin & (xr > .7) & (xr < 3.7) & (P[:, 2] > .15) & (col.min(1) > .66); r[frame] = .38; m[frame] = .5      # rain-coated nose cap, bare window frames
    elif '_fan_dark' in name or '_engine_dark' in name: q = k != S.HOT; r[q] = .42; m[q] = .4
    elif 'antennas' in name: r[k == S.DARK] = .40
    elif name == 'kc10_tail_core' or '_core' in name: q = k == S.METAL; r[q] = .38
    return r, m


def bake_ao(parts, res, samples):
    """AO per set. Three passes into the same images: aircraft without gear (boom stowed, doors away); gear doors closed, legs away; legs and wheels down, no doors."""
    sc = bpy.context.scene; device(sc); sc.cycles.samples = samples; w = bpy.data.worlds.new('_ao'); old = sc.world; sc.world = w; w.light_settings.distance = AO_REACH; vis = [p.o for p in parts]; im = {}
    for key in S.SETS:
        nt = bpy.data.materials[key].node_tree; i = bpy.data.images.new('_ao_'+key, res, res, alpha=False, float_buffer=True); i.colorspace_settings.name = 'Non-Color'; n = nt.nodes.new('ShaderNodeTexImage'); n.image = i; im[key] = (i, n, nt)
        for q in nt.nodes: q.select = False
        n.select = True; nt.nodes.active = n
    hide = {o: o.hide_render for o in bpy.data.objects}
    for o in bpy.data.objects:
        if o.type == 'MESH' and o not in vis: o.hide_render = True
    gear = [o for o in vis if o.name.startswith('kc10_gear')]; doors = [o for o in gear if S.is_door(o.name) or S.is_wingdoor(o.name)]; legs = [o for o in gear if o not in doors]; air = [o for o in vis if o not in gear]
    for step, (fr, now, off) in enumerate(((100, air, gear), (100, doors, legs), (200, legs, doors))):
        S.frame(fr)
        for o in vis: o.hide_render = o in off
        for o in bpy.data.objects: o.select_set(False)
        for o in now: o.select_set(True)
        bpy.context.view_layer.objects.active = now[0]; bpy.ops.object.bake(type='AO', use_clear=step == 0, margin=2); S.say('AO pass', step)
    for o, h in hide.items(): o.hide_render = h
    out = {}
    for key, (i, n, nt) in im.items(): a = np.empty(res*res*4, np.float32); i.pixels.foreach_get(a); out[key] = np.clip(a.reshape(res, res, 4)[..., 0], 0, 1); nt.nodes.remove(n); bpy.data.images.remove(i)
    sc.world = old; bpy.data.worlds.remove(w); S.frame(100); return out


def device(sc):
    sc.render.engine = 'CYCLES'; sc.cycles.device = 'CPU'
    if '--gpu' in S.args():
        try:
            pr = bpy.context.preferences.addons['cycles'].preferences
            for kind in ('OPTIX', 'CUDA'):
                try: pr.compute_device_type = kind
                except TypeError: continue
                pr.refresh_devices() if hasattr(pr, 'refresh_devices') else pr.get_devices(); hit = [d for d in pr.devices if d.type == kind]
                if hit:
                    for d in pr.devices: d.use = d.type == kind
                    sc.cycles.device = 'GPU'; S.say('Cycles device', kind); return
        except Exception as e: S.say('GPU setup failed', repr(e))
    S.say('Cycles device CPU')


def look(a, pix, size):
    """bilinear AO at the texels `pix` of an atlas `size` wide"""
    n = a.shape[0]; row, col = np.divmod(pix, size); fy, fx = (row+.5)*n/size-.5, (col+.5)*n/size-.5; j, i = np.clip(np.floor(fy).astype(int), 0, n-2), np.clip(np.floor(fx).astype(int), 0, n-2); u, v = np.clip(fx-i, 0, 1), np.clip(fy-j, 0, 1)
    return ((a[j, i]*(1-u)+a[j, i+1]*u)*(1-v)+(a[j+1, i]*(1-u)+a[j+1, i+1]*u)*v).astype(np.float32)


def nodes(key, nm, rm):
    """image nodes NM and ROUGHMET (made after the base color node), linked for renders; the export stage reads the node names"""
    nt = bpy.data.materials[key].node_tree; N, K = nt.nodes, nt.links; pb = next(n for n in N if n.type == 'BSDF_PRINCIPLED')
    for n in [n for n in N if n.name in ('NM', 'ROUGHMET') or n.name.startswith('R_')]: N.remove(n)
    uv = next((n for n in N if n.type == 'UVMAP'), None) or N.new('ShaderNodeUVMap'); uv.uv_map = 'UVMap'
    def new(kind, name, x, y): n = N.new(kind); n.name = n.label = name; n.location = (x, y); return n
    a, b = new('ShaderNodeTexImage', 'NM', -900, -350), new('ShaderNodeTexImage', 'ROUGHMET', -900, -50); a.image, b.image = nm, rm
    for n in (a, b): K.new(uv.outputs['UV'], n.inputs['Vector'])
    s = new('ShaderNodeSeparateColor', 'R_split_rm', -600, -50); K.new(b.outputs['Color'], s.inputs[0]); K.new(s.outputs[1], pb.inputs['Roughness']); K.new(s.outputs[2], pb.inputs['Metallic'])
    s = new('ShaderNodeSeparateColor', 'R_split_nm', -600, -350); i = new('ShaderNodeMath', 'R_green_up', -430, -350); i.operation = 'SUBTRACT'; i.inputs[0].default_value = 1; c = new('ShaderNodeCombineColor', 'R_join_nm', -260, -350); m = new('ShaderNodeNormalMap', 'R_normal', -90, -350); m.uv_map = 'UVMap'
    K.new(a.outputs['Color'], s.inputs[0]); K.new(s.outputs[1], i.inputs[1]); K.new(s.outputs[0], c.inputs[0]); K.new(i.outputs[0], c.inputs[1]); K.new(s.outputs[2], c.inputs[2]); K.new(c.outputs[0], m.inputs['Color']); K.new(m.outputs[0], pb.inputs['Normal'])


def main():
    out = S.opt('--out'); sc = S.scale(); S.frame(100); parts = [S.Part(o) for o in S.visual()]; cls = S.classify(parts); aof = os.path.join(out, 'base', 'ao.npz')
    if '--reuse-ao' in S.args() and os.path.exists(aof): AO = dict(np.load(aof))
    else: AO = bake_ao(parts, AO_RES, int(S.opt('--ao-samples', 96))); np.savez(aof, **AO)
    for key, cfg in S.SETS.items():
        mine = [p for p in parts if S.set_of(p.name) == key]; size, ms = round(cfg['size']*sc), round(cfg['msize']*sc); base = S.load_png(os.path.join(out, 'base', cfg['img']+'.png')).reshape(-1, 4)[:, :3]
        if len(base) != size*size: S.die('base color has another size: run paint_kc10.py with the same --scale')
        for res, what in {size: 'c', ms: 'm'}.items() if size != ms else ((size, 'cm'),):
            R = S.Raster(mine, res); n = len(R.pix); ao = look(AO[key], R.pix, res); mult = np.ones(n, np.float32); dirt = np.zeros(n, np.float32); H, rough, metal = (np.zeros(n, np.float32) for _ in range(3)); dens = np.ones(n, np.float32)
            clean = base[R.pix] if res == size else base.reshape(size, size, 3)[(R.pix//res)*(size//res)+size//res//2, (R.pix % res)*(size//res)+size//res//2]
            mark = np.load(os.path.join(out, 'base', f'mark_{key}.npy')) if res == size else None
            if mark is not None and len(mark) != n: S.die('mark file does not fit this atlas: run paint_kc10.py again')
            for p, m, t, w in R.slices():
                P = R.pos(p, t, w); f = p.tf[t]; fn = p.tn[t]; k = cls[p.name]['kind'][f]; a, b, *_ = p.singular(p.uv()); px = 1/(np.sqrt(a*b)*res)[t]; o = cls[p.name]['outer'][f]
                if S.is_door(p.name) or S.is_wingdoor(p.name): ao[m] = np.where(o, ao[m], np.maximum(ao[m], .75))      # insides are seen open
                ln, fa, st = lines(p.name, P, fn, k, px, o); H[m] = -DEEP*ln-DEEP/2*fa; dens[m] = px
                if mark is not None: q = np.where(mark[m], .35, 1.); mult[m] = (1-INK*ln*q)*(1-INK_FAST*fa*q)*(1+(k == S.SKIN)*(.018*(noise(P, (2.6, .5, .5))-.5)+.010*(noise(P, (.6, .09, .09), 1)-.5)))
                dirt[m] = st
                if 'm' in what: rough[m], metal[m] = finish(p.name, P, fn, k, px, clean[m]); rough[m] += .10*st+.08*ln
            src = S.grow(R.own, res, 16 if res > 2048 else 10); have = src >= 0; inv = np.zeros(res*res, np.int32); inv[R.pix] = np.arange(n); full = inv[src]
            if 'c' in what:
                mult *= 1-AO_INK*(1-ao)**1.2; print('DETAIL', key, 'mean AO %.3f, multiplier mean %.3f min %.3f' % (ao.mean(), mult.mean(), mult.min()))
                im = S.save_png(os.path.join(out, cfg['img']+'.png'), cfg['img'], np.where(have[:, None], base*mult[full][:, None]*(1-dirt[full][:, None]*TINT), base), res); S.base_node(key).image = im
            if 'm' in what:
                I = np.where(have, H[full], 0).reshape(res, res); gx, gy = np.zeros_like(I), np.zeros_like(I); gx[:, 1:-1] = (I[:, 2:]-I[:, :-2])/2; gy[1:-1] = (I[2:]-I[:-2])/2; d = np.where(have, dens[full], 1).reshape(res, res); own = (R.own >= 0).reshape(res, res)
                N = np.stack([-gx/d, gy/d, np.ones_like(I)], -1); N[~own] = (0, 0, 1); N /= np.linalg.norm(N, axis=-1, keepdims=True)      # image rows run up (+V): DirectX green = -(-dH/dV)
                nm = S.save_png(os.path.join(out, cfg['maps']+'_nm.png'), cfg['maps']+'_nm', N.reshape(-1, 3)*.5+.5, res, True)
                rm = S.save_png(os.path.join(out, cfg['maps']+'_roughmet.png'), cfg['maps']+'_roughmet', np.where(have[:, None], np.column_stack((ao, rough, metal))[full], np.array([1, .45, 0], np.float32)), res, True); nodes(key, nm, rm)
            S.say(key, res, what)
    S.save_blend(out)
    S.say('DETAIL done')


if __name__ == '__main__':
    try: main()
    except Exception: import traceback; traceback.print_exc(); S.die('detail_kc10 failed')
