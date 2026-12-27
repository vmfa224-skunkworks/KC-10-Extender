# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Shape tables for the KC-10A hose (values 950 to 952): python3 -B stages/bake_kc10.py [OUT.json]   (default hose_bake_kc10.json beside this file)

Three shapes on the hose of hose_geom.py: slinky (with the flop of the plug-in folded in), droop, whip. The chain is rooted at the basket, so the tip cannot leave it; the extra hose of a bent shape comes out of the tunnel.
No wave within NO_WAVE of the exit (receivers push 3.4 to 6.3 m of hose in: a wave there would slide into the tunnel), and the droop at value 1 is
DROOP deep instead of growing with the length (in contact the real hose stays nearly straight).
joints[j] = joint j + 1 counted FROM THE BASKET, unit 30 deg, + = tanker end up. No draw-argument numbers in the file: those are layout.HOSE['wave']."""
import json, math, os, sys
sys.dont_write_bytecode = True
import hose_geom as G
from math import pi, sin, exp
sm = G.sm; UNIT = 30.0; H = G.HOSE
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'hose_bake_kc10.json'); os.makedirs(os.path.dirname(os.path.abspath(OUT)), exist_ok=True)
NO_WAVE, DROOP = .30, .60            # share of L; m
SIZE = 0.67                          # overall size of the shapes, by eye
LQ = 14.2291 - 3.0                   # m, wave length the sizes below are given for
SL_AMP, SL_SPEED, SL_LEN, SL_HUMPS, SL_BOUNCE, SL_TAU = 0.25, 14.0, 4.0, 2, 0.5, 1.5      # height, speed, length, humps, bounce, decay
WH_LEN, WH_AMP, WH_TAU = 4.0, 0.30 * SIZE, 0.8; SPAN = SL_HUMPS * SL_LEN; EASE = 2.4

REST = H.rest(1.0)[0]; p0 = H.chain(REST, 1.0); ZX, S = H.crossing(p0); D = S - H.RIG; X0 = NO_WAVE * H.L; W = D - X0
FLOP = 0.25 * W / LQ                 # depth and period of the flop: grow with the wave length
T_WH = 1.3 * (W + WH_LEN) / (LQ + WH_LEN); T_SL = (2 * W + SPAN) / SL_SPEED             # pulse speeds
win = lambda y: sm((W - y) / EASE) * sm(y / EASE)                                      # y = m from the front of the sleeve; 0 beyond W
belly = lambda y: -sin(pi * y / W) ** 2 if 0 < y < W else 0.0
def slinky(p):
    t = p * T_SL; run, amp = SL_SPEED * t, -SL_AMP * SIZE * exp(-t / SL_TAU); edge = sm(p / .04) * sm((1 - p) / .04); flop = t * exp(1 - t / FLOP)
    def f(y):
        a, b, q = run - y, run - (2 * W - y), 0.0
        if 0 < a < SPAN: q = sin(pi * a / SL_LEN) ** 2
        if 0 < b < SPAN: q += SL_BOUNCE * sin(pi * b / SL_LEN) ** 2
        return edge * (amp * q * sm(y / 1.2) + flop * belly(y))
    return f
def droop(v): return lambda y: DROOP * v * belly(y)
def whip(p):
    t = p * T_WH; c = (W + WH_LEN) * p; amp = -WH_AMP * exp(-t / WH_TAU) * sm(p / .05) * sm((1 - p) / .05)
    return lambda y: amp * sin(pi * (c - y) / WH_LEN) ** 2 * sm(y / 1.2) if 0 < c - y < WH_LEN else 0.0
B0 = G.bends(REST); ramp = [0.0] + [sm((s - H.RIG) / W) for s in H.nodes_s()[1:]]
def fit(f):
    """joint values so that every node keeps its height plus f; the horizontal shortening pulls hose out of the tunnel, which lifts a sloping hose at the exit: a smooth ramp over the
    wave length lowers it until it passes the exit exactly where the resting hose does"""
    f0 = [0.0] + [f(s - H.RIG) * win(s - H.RIG) for s in H.nodes_s()[1:]]
    if max(map(abs, f0)) < 1e-9: return [0.0] * H.NJ
    def angles(c): z = [q[1] + e - c * r for q, e, r in zip(p0, f0, ramp)]; return [REST[0]] + [math.asin((b - a) / G.SL) for a, b in zip(z[1:], z[2:])]
    c = 0.0
    for _ in range(8): c += H.crossing(H.chain(angles(c), 1.0))[0] - ZX
    return [math.degrees(b - a) / UNIT if abs(b - a) > 1e-7 else 0.0 for a, b in zip(B0[1:], G.bends(angles(c))[1:])]
def table(name, n, fn, seconds, **more):
    keys = [i / n for i in range(n + 1)]; rows = [fit(fn(k)) for k in keys]
    return dict(name=name, seconds=round(seconds, 3), largest_joint_value=round(max(abs(v) for r in rows for v in r), 4), **more, keys=[round(k, 6) for k in keys], joints=[[round(r[j], 5) + 0.0 for r in rows] for j in range(H.NJ)])
T = [table('slinky', round(T_SL / .0268), slinky, T_SL, flop_m=round(FLOP, 3), flop_peak_s=round(FLOP, 3)), table('droop', 8, droop, 0.0, depth_m=DROOP), table('whip', round(T_WH / .031), whip, T_WH)]
print('hose %.2f m, wave length %.2f m, no wave within %.2f m of the exit' % (S, W, X0))
for t in T: print('  ', t['name'], len(t['keys']), 'keys', t['seconds'], 's, largest joint %.2f deg' % (t['largest_joint_value'] * UNIT), sum(any(c) for c in t['joints']), 'joints move')
json.dump(dict(unit_deg=UNIT, size=SIZE, rooted='basket', segments=H.NJ, segment_m=G.SL, rigid_m=round(H.RIG, 3), no_bend_before_m=round(X0, 3), hose_m=round(S, 3), tables=T), open(OUT, 'w'), separators=(',', ':')); print(OUT, os.path.getsize(OUT))
