# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A Extender: the ONE file of shared numbers. Pure Python + json, no bpy: importable anywhere.

Measured numbers live in ref/dims.json (source, confidence, tolerance) and are read here with R('section.key'); a part imports this
file and never re-types a number. Comments give confidence: [drawing] Boeing DC-10-30 CAD / airport document, [photo] measured on
photos, [published], [estimated]; DECISION = chosen here, inside a range or without a source.

FRAMES   reference: x = meters AFT of the nose tip, y = LEFT, z = above the center of the body circle; fuselage level.
         model (Blender): +X forward, +Y LEFT, +Z up:  X = NOSE_X - x, Y = y, Z = z.      DCS: (x, y, z) = model (X, Z, -Y): dcs().
         Names ending in _x / x_* and all profile tables count AFT of the nose: convert with X() or P(). Points (lip, exit, pivot, end,
         basket, plug_tip, VIEW) are MODEL points.
DRAWN, PARKED, FLIGHT (three wing shapes! the model is built in the FLIGHT shape):
         DRAWN  = Boeing's drawing, neither parked nor flying. WING_PLANFORM z_qc and everything in dims.json: add flex_z(y) for flight.
         PARKED = drawn + parked_z(y) (tip 0.56 LOWER than drawn). For comparing with ramp photos only: never build it.
         FLIGHT = drawn + flex_z(y) (tip 0.90 HIGHER). Already in, add nothing: ENGINE / ENGINES axis_z, lip, exit; wing_z(); VIEW; lua_model().
         No bend at all: body, tail, TAIL_ENGINE, gear, boom, CDS, HOSE.       `python3 layout.py` prints the self-check table."""
import json
import os
import sys
from bisect import bisect_right
from math import sin, cos, tan, radians, degrees, sqrt, hypot, atan2

_HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(_HERE, 'ref', 'dims.json')) as _f:
    DIMS = json.load(_f)


def R(path):
    """measured value from ref/dims.json, e.g. R('engine.y') -> 8.18"""
    o = DIMS
    for p in path.split('.'):
        o = o[p]
    return o['v'] if isinstance(o, dict) and 'v' in o else o


def _all(section): return {k: R(section+'.'+k) for k in DIMS[section] if isinstance(DIMS[section][k], (dict, list))}


# ------------------------------------------------------------------ frame
# DECISION: the nose gear carries 8 % of the weight about the origin (keep 5 .. 12 %)
NOSE_X = round(round((R('main_gear.x')-.08*(R('main_gear.x')-R('nose_gear.x')))/.05)*.05, 2)                     # 28.80
LENGTH = R('overall.length')                  # 55.35 [drawing]: nose to the tip of the TAIL ENGINE plug
LENGTH_WITH_BOOM = R('overall.length_with_stowed_boom')  # 55.50 [photo +-0.15]: the stowed boom ends a little behind the plug
TAIL_CONE_END_X = R('fuselage.tail_cone_end_x')          # 51.99 [drawing]: end of the body, under the tail engine
HALF_SPAN = 25.214                            # [drawing, CAD tip]; printed half span 25.195; no winglets
HEIGHT = R('overall.height')                  # 17.70 [published]
FDL_Z = 0.0                                   # model Z of the reference line


def X(x_ref):
    """reference x (aft of the nose tip) -> model X"""
    return NOSE_X-x_ref


def P(x_ref, y, z):
    """reference point -> model point"""
    return (NOSE_X-x_ref, y, z)


def dcs(X_, Y_, Z_):
    """model point -> DCS (x fwd, y up, z right)"""
    return (X_, Z_, -Y_ if Y_ else 0.0)


def _pchip(xs, ys):
    """monotone cubic through the points: smooth, no overshoot"""
    n = len(xs); h = [xs[i+1]-xs[i] for i in range(n-1)]; d = [(ys[i+1]-ys[i])/h[i] for i in range(n-1)]
    m = [d[0]]+[0.0 if d[i-1]*d[i] <= 0 else (3*(h[i-1]+h[i]))/((2*h[i]+h[i-1])/d[i-1]+(h[i]+2*h[i-1])/d[i]) for i in range(1, n-1)]+[d[-1]]

    def f(x):
        if x <= xs[0]: return ys[0]
        if x >= xs[-1]: return ys[-1]
        i = bisect_right(xs, x)-1; t = (x-xs[i])/h[i]; a = 1-t
        return a*a*(1+2*t)*ys[i]+t*t*(3-2*t)*ys[i+1]+h[i]*t*a*(a*m[i]-t*m[i+1])
    return f


def _lin(rows, x):
    """straight-line table [(x, y), ...], ends held"""
    if x <= rows[0][0]: return rows[0][1]
    for (a, u), (b, v) in zip(rows, rows[1:]):
        if x <= b: return u+(v-u)*(x-a)/(b-a)
    return rows[-1][1]


# ------------------------------------------------------------------ body [drawing, +-0.05]: a true CIRCLE in the constant section, no double lobe
FUSE_R = R('overall.fuselage_diameter')/2     # 3.01
FUSE_TOP, FUSE_BOTTOM = FUSE_R, -FUSE_R
FIN_TOP = R('overall.fin_tip_z')              # 12.475
CONSTANT_SECTION = tuple(R('fuselage.constant_section'))         # x 12.0 .. 33.1; the keel stays flat to 37.68
NOSE_PROFILE = R('fuselage.nose_profile')     # [dict(x, z_top, z_bot, half_width)]
AFT_PROFILE = R('fuselage.tail_profile')      # same; crown aft of 49.85 and half width aft of 47.25 are from photos, +-0.1
_u = lambda x: sqrt(max(x, 0.0)) if x < 9 else 3.0+(x-9.0)/6.0      # sqrt spacing in the nose = a ROUND nose; C1 at x 9
_B = [(p['x'], p['z_top'], p['z_bot'], p['half_width']) for p in NOSE_PROFILE]+[(12.0, FUSE_R, -FUSE_R, FUSE_R)] \
    + [(p['x'], p['z_top'], max(p['z_bot'], -FUSE_R), p['half_width']) for p in AFT_PROFILE]+[(51.99, 1.17, 1.17, 0.0)]
_F = [_pchip([_u(b[0]) for b in _B], [b[k] for b in _B]) for k in (1, 2, 3)]


def body_z_top(x_ref): return _F[0](_u(x_ref))
def body_z_bottom(x_ref): return _F[1](_u(x_ref))
def body_half_width(x_ref): return _F[2](_u(x_ref))
def body_z(x_ref):
    """(top, bottom) of the plain body (no wing fairing, no boom operator tub) at a station aft of the nose"""
    return body_z_top(x_ref), body_z_bottom(x_ref)


def body_z_wide(x_ref):
    """height of the widest point: DECISION middle of crown and keel (true in the constant section, unmeasured on nose and tail).
    A ring = rlib.xring(X(x), body_half_width(x), *body_z(x), body_z_wide(x))"""
    return (body_z_top(x_ref)+body_z_bottom(x_ref))/2


def body_skin_z(x_ref, y, lower=True):
    """z of the plain skin at a station and side offset (ellipse)"""
    t, b = body_z(x_ref); w = body_half_width(x_ref); h = (t-b)/2*sqrt(max(0.0, 1-(y/w)**2)); return (t+b)/2+(-h if lower else h)


# details: dicts as in dims.json, x aft of the nose. Confidence there
RADOME_JOINT = R('fuselage.radome_joint'); NOSE_CAP = R('fuselage.nose_black_cap'); COCKPIT_WINDOWS = R('fuselage.cockpit_windows')
DOORS = {k: R('fuselage.doors.'+k) for k in DIMS['fuselage']['doors'] if k != 'bulk_L'}      # bulk_L is an airliner door: NOT on the KC-10
WINDOWS = R('fuselage.windows'); RECEPTACLE = R('fuselage.receptacle'); RECEPTACLE_MARKING = R('fuselage.receptacle_marking')
CROWN_ITEMS = R('fuselage.crown_items')      # +-0.5 [photo]
APU_EXHAUST = dict(R('fuselage.apu_exhaust'), x=[48.32, 50.10])      # two photo fits agree within .2 (reference: 47.0 .. 48.9 +-.4)
# boom operator's station [photo +-0.3 in x]: a tub on the keel, its flat REAR face is the wide window, behind it an open dark recess up to the boom pivot
OPERATOR = dict(R('fuselage.boom_operator_station'), recess_x=[41.35, 43.10], recess_half_width_front=.73, recess_half_width_aft=.55)      # recess: as built
# wing-to-body fairing [drawing]. `section` = half outline (y, z) at full size (x 24 .. 36), drawn mirrored; the lobes at y 1.1 .. 2.9 are the lowest part
BELLY_FAIRING = dict(x_start=R('fuselage.belly_fairing')['x'][0], x_end=R('fuselage.belly_fairing')['x'][1], z_bottom=-2.96, half_width_max=3.14,
                     section=[(3.01, 0.0), (3.05, -.37), (3.09, -.60), (3.14, -.65), (3.14, -2.42), (3.03, -2.52), (2.90, -2.60), (2.77, -2.74), (2.66, -2.85), (2.50, -2.92),
                              (2.21, -2.96), (1.78, -2.96), (1.40, -2.92), (1.25, -2.88), (1.10, -2.80)],
                     front_edge=[(20.60, -2.38), (20.29, -2.24), (20.04, -2.06), (19.73, -1.66), (19.61, -1.20), (19.69, -.83), (20.09, -.38), (20.78, -.08), (21.88, .02),       # (x aft, z), side view
                                 (23.09, -.08), (23.77, -.25), (24.39, -.43), (25.18, -.47)],
                     rear_edge=[(36.38, -.74), (37.55, -1.01), (38.74, -1.41), (39.49, -1.78), (39.80, -2.14), (39.72, -2.27), (39.28, -2.40), (38.65, -2.49), (37.15, -2.61)])

# ------------------------------------------------------------------ wing [drawing planform; heights below; built in the FLIGHT shape]
FLEX_TIP = .90                                # DECISION [photo +-0.4]: five flying photos put the tip at z .23 .. 1.55, median .85, drawn -.04
PARKED_DROOP_TIP = .56                        # DECISION: Boeing's NOMINAL tip clearance 4.42 (range 4.37 .. 4.95 = droop .03 .. .61)
FLEX_Y0 = FUSE_R                              # no bending inside the body


def _bend(y):
    a = abs(y)
    return 0.0 if a <= FLEX_Y0 else ((a-FLEX_Y0)/(HALF_SPAN-FLEX_Y0))**2


def flex_z(y):
    """Z to ADD to a DRAWN height at span station y (either sign) for the flight shape: 0 at the body side, FLEX_TIP at HALF_SPAN"""
    return FLEX_TIP*_bend(y)


def parked_z(y):
    """Z to ADD to a DRAWN height for a PARKED wing (negative). Only for comparing with ramp photos"""
    return -PARKED_DROOP_TIP*_bend(y)


# as built: (y, z of the leading edge, z of the trailing edge, thickness / chord), z as DRAWN. Each section touches the CAD FRONT view's upper and lower
# outline and ends on the trailing edge of the CAD SIDE view, which gives the twist: 5.9 deg nose up at the body, 5.0 nose down at y 25.2 (it was an estimate here: 3 and 0)
WING_SECTION = [(3.01, -1.118, -2.342, .1390), (4.0, -1.036, -2.090, .1267), (4.75, -.996, -1.898, .1198), (6.0, -.940, -1.579, .1084), (7.34, -.872, -1.277, .0945), (8.0, -.848, -1.138, .0898), (8.5, -.826, -1.058, .0880),
                (9.48, -.790, -.990, .0890), (12.0, -.728, -.844, .0950), (15.0, -.619, -.652, .0937), (18.0, -.506, -.461, .0917), (20.0, -.432, -.337, .0912), (22.74, -.340, -.174, .0895), (24.0, -.303, -.100, .0880), (25.21, -.275, -.033, .0860)]
_ws = [_pchip([q[0] for q in WING_SECTION], [q[k] for q in WING_SECTION]) for k in (1, 2, 3)]
# planform rows (y, x_le, x_te) [drawing]; twist, t/c and z of the 25 % chord point come from WING_SECTION. The real skin: part_wing.wing_surface_z (it has camber; wing_z() below has none)
_P = [(0.0, 19.345, 33.117), (3.01, 21.703, 33.550), (4.75, 23.065, 33.800), (6.0, 24.044, 33.980), (7.34, 25.094, 34.172), (9.48, 26.770, 34.480),      # 0.0 = inside the body; 9.48 = the trailing edge break
      (12.0, 28.743, 35.656), (15.0, 31.093, 37.057), (18.09, 33.513, 38.499), (22.74, 37.155, 40.670), (25.02, 38.941, 41.734), (HALF_SPAN, 39.340, 41.825)]      # square tip, rounded front corner
_W = [(y, a, b, round(degrees(atan2(_ws[0](y)-_ws[1](y), b-a)), 2), round(_ws[2](y), 4), round(.75*_ws[0](y)+.25*_ws[1](y), 3)) for y, a, b in _P]
WING_PLANFORM = [dict(y=y, x_le=a, x_te=b, chord=round(b-a, 3), twist_deg=t, t_over_c=c, z_qc=z, z_qc_parked=round(z+parked_z(y), 3)) for y, a, b, t, c, z in _W]
TE_KINK_Y = R('wing.te_kink_y'); WING_TIP = R('wing.tip')
SLATS, CONTROL_SPANS = R('wing.slats'), R('wing.control_spans')
# drawn hinge / front edges in plan, (y, x aft) [drawing]
CONTROL_LINES = dict(inboard_flap_front=[(3.01, 31.57), (7.34, 32.18)], inboard_aileron_front=[(7.34, 32.34), (9.43, 32.629)], outboard_flap_front=[(9.48, 33.34), (17.66, 37.35)],
                     outboard_aileron_front=[(18.09, 37.35), (22.74, 39.80)])
# hinge fairings, THREE a side: as built [two fitted photos, +-.12]. They END `te_gap` ahead of the trailing edge (reference: at it); depth below the lower skin
FLAP_FAIRINGS = [dict(y=6.28, x=(30.45, 33.15), length=2.70, depth=1.14, width=.26, te_gap=.87), dict(y=12.12, x=(31.55, 35.05), length=3.50, depth=1.15, width=.30, te_gap=.67), dict(y=15.98, x=(34.05, 36.95), length=2.90, depth=.98, width=.28, te_gap=.55)]


def _row(rows, y, key):
    y = min(max(abs(y), rows[0]['y']), rows[-1]['y'])
    for a, b in zip(rows, rows[1:]):
        if y <= b['y']: return a[key]+(b[key]-a[key])*(y-a['y'])/(b['y']-a['y'])


def wing_x(y): """(leading, trailing edge) aft of the nose"""; return _row(WING_PLANFORM, y, 'x_le'), _row(WING_PLANFORM, y, 'x_te')
def wing_z(y): """model Z of the 25 % chord point, FLIGHT shape"""; return _row(WING_PLANFORM, y, 'z_qc')+flex_z(y)


# ------------------------------------------------------------------ tail [drawing]; no bend
FIN = _all('fin')                             # outline, rudder_hinge, rudder_second_hinge, shelf: (x aft, z); rudder_split_z 9.22; free_area
_ft = lambda z: 51.72+(z-6.62)*2.57/5.855     # fin trailing edge; below z 6.62 the fixed shelf takes over
# rows for rlib.Planform(axis='z', camber=0): the first is buried in the tail engine cowl (its crown there is z 6.06 .. 5.87)
FIN_PLANFORM = [dict(z=z, x_le=a, x_te=round(b, 3), t_over_c=t) for z, a, b, t in ((5.70, 44.80, _ft(5.70), .078), (6.62, 45.69, _ft(6.62), .081), (12.067, 50.99, _ft(12.067), .080), (12.28, 51.27, _ft(12.28), .083), (FIN_TOP, 51.90, 54.29, .095))]      # the foot has a small fillet from x 44.79
TAILPLANE = _all('tailplane'); TAILPLANE_HALF_SPAN = 10.853      # printed 10.845
# rows for rlib.Planform(camber=0): z = middle height, t/c .087 at every station of the front view; 10.0 deg up. First row inside the body
TAILPLANE_PLANFORM = [dict(y=y, x_le=a, x_te=b, z=round(.924+.1763*(y-3), 3), t_over_c=.087) for y, a, b in
                      ((.80, 42.79, 50.794), (2.24, 43.98, 51.272), (10.53, 50.795, 54.026), (TAILPLANE_HALF_SPAN, 51.486, 54.134))]

# ------------------------------------------------------------------ engines: three F103-GE-100 (CF6-50C2)
_E = _all('engine'); _ey = _E['y']; _ef = flex_z(_ey); _ez = round(_E['axis_z']+_ef, 3); _et = radians(_E['toe_in_deg'])
_ay = lambda s: round(_ey+s*tan(_et), 3)      # y of the axis s meters aft of the lip: the rear end stands farther OUTBOARD
ENGINE = dict(y=_ey, lip_x=_E['intake_lip_x'], axis_z=_ez, length=7.20, diameter=_E['max_diameter'], width=2.70,      # LEFT wing engine, FLIGHT. A little taller (2.91) than wide (2.70)
              flex=round(_ef, 3), axis=(-cos(_et), sin(_et), 0.0), toe_in_deg=_E['toe_in_deg'],      # unit vector AFT, left engine: level, toed in 1.4 deg [drawing]. y = at the lip
              lip=P(_E['intake_lip_x'], _ey, _ez), exit=P(26.97, _ay(6.37), round(_ez+.02, 3)), exit_d=1.06,      # exit = CORE nozzle. the drawing's exhaust is .6 too long for the KC-10 (27.60, .91; plug 28.05)
              fan_cowl_end_x=_E['fan_cowl_end_x'], fan_exit_r=1.18, core_r_at_fan_exit=.93,      # the open dark fan annulus lies between them
              plug_tip=P(27.80, _ay(7.20), round(_ez+.02, 3)), highlight_d=_E['intake_highlight_diameter'],
              throat_d=1.96, fan_d=1.96, fan_x=22.05, spinner_d=.75,             # DECISION, look only: fan_d is the visible disc (the real fan is 2.19); fan 1.45 +-.1 behind the lip
              lip_rel=(1.10, -1.09),                                            # DECISION: front of the lip, about .09 outside the 2.02 inner circle
              side_profile=[(p['x'], p['z_top'], p['z_bot']) for p in _E['side_profile']],       # (s aft of the lip, top, bottom) relative to axis_z
              core_profile=[(3.24, .960, -.900), (3.90, .992, -.912), (4.45, .976, -.896), (4.90, .888, -.818), (5.40, .790, -.730), (5.87, .684, -.634), (6.15, .612, -.572), (6.37, .550, -.510)],
              cowl_half_width=[(0.02, 1.09), (.1, 1.11), (.3, 1.175), (.6, 1.24), (1.0, 1.285), (1.6, 1.33), (2.4, 1.348), (3.2, 1.325), (3.7, 1.29), (4.0, 1.24), (4.25, 1.16)],      # (s aft of the lip, half width) about the toed axis
              core_half_width=[(3.24, .972), (4.45, .977), (4.90, .879), (5.40, .771), (5.87, .660), (6.37, .530)],      # 4.5 % wider than high in front
              pylon=dict(x=(21.85, 31.47), width=.41, z_front=-1.44, z_rear=-1.35), strakes=dict(count_per_nacelle=2, x=[20.70, 21.75], height=.235, clock_deg_from_top=[-43, 43]),
              reversers='look not studied')
ENGINES = [dict(ENGINE, number=n, side=s, y=s*_ey, axis=(ENGINE['axis'][0], s*ENGINE['axis'][1], 0.0), **{k: (ENGINE[k][0], s*ENGINE[k][1], ENGINE[k][2]) for k in ('lip', 'exit', 'plug_tip')}) for n, s in ((1, 1), (3, -1))]      # 1 = LEFT, 3 = RIGHT
_T = _all('engine2')
TAIL_ENGINE = dict(number=2, y=0.0, lip_x=_T['lip_x'], axis_z=_T['inlet_center_z'], length=12.78, diameter=2.85,      # length: lip to NOZZLE (54.50); plug tip .88 farther
                   lip=P(_T['lip_x'], 0.0, _T['inlet_center_z']), inlet_d=_T['inlet_inner_diameter'], lip_rel=(1.18, -1.32),      # the bottom of the cowl hangs lower than the inlet circle
                   profile=[(p['x'], p['z_top'], p['z_bot'], p['half_width']) for p in _T['profile']],       # cowl: (x aft, z top, z bottom, half width), absolute z
                   cowl_end=dict(x=52.25, z_top=5.65, z_bot=3.21, half_width=1.21),       # a circle of about 1.21. Crisp lip of the open dark FAN ANNULUS (rear quarter photos); the fin shelf closes its top
                   core=[(52.0, .967, 4.43), (52.81, .900, 4.396), (53.40, .808, 4.372), (54.12, .655, 4.342), (54.50, .540, 4.326)],
                         # (x aft, radius, axis z): the exhaust axis runs 0.5 LOWER than the inlet's
                   exit=P(54.50, 0.0, 4.33), exit_d=1.05,      # shorter and wider than the CAD's (54.88, .94)
                   plug_tip=P(*[_T['plug_tip'][0], 0.0, _T['plug_tip'][1]]), plug_r=.32,
                   fan_x=49.2,                                                  # [estimated] the real fan sits 7.5 m down the straight duct: from outside only a dark hole. A dark disc 2 m in is enough
                   # the "banjo": a short thin pylon blade between crown and cowl. Daylight ahead of 43.23 and behind 50.6. No fairing around the duct outside
                   pylon=dict(x=(43.23, 50.28), z=(2.2, 3.4), half_width=_T['support_pylon']['half_width'], rear_foot=[(50.28, 2.98), (50.35, 2.6), (50.6, 2.25)]),
                   shelf=[tuple(q) for q in FIN['shelf']],                       # closed outline (x aft, z): fixed block under the rudder, runs out over the core cowl
                   shelf_half_width=[(50.58, .20), (52.75, .20), (53.24, .17), (53.74, .14), (54.33, .08), (54.88, .01)])      # (x aft, half width): square from the side, a thin edge from behind

# ------------------------------------------------------------------ gear [drawing]; down. No bend
_nt, _mt = tuple(R('nose_gear.tire')), tuple(R('main_gear.tire'))                # (diameter, width)
GROUND_Z_NOSE, GROUND_Z_MAIN = R('overall.ground_z_at_nose_gear'), R('overall.ground_z_at_main_gear')      # -5.27 / -5.22: nose UP .13 deg
GROUND_Z = GROUND_Z_MAIN
# axle heights: DECISION. The drawing shows loaded (flattened) tires, axles .11 / .04 lower. The model's round tires stand ON the drawn ground line.
GEAR = dict(nose_x=R('nose_gear.x'), main_x=R('main_gear.x'), main_y=R('main_gear.y'), center_x=R('center_gear.x'), nose_wheel_spacing=R('nose_gear.wheel_spacing'),
            nose_tire=_nt, main_tire=_mt, center_tire=_mt, main_axle_spacing=R('main_gear.axle_spacing'), main_wheel_spacing=R('main_gear.wheel_spacing'), center_wheel_spacing=R('center_gear.wheel_spacing'),
            nose_axle_z=round(GROUND_Z_NOSE+_nt[0]/2, 3), main_axle_z=round(GROUND_Z_MAIN+_mt[0]/2, 3), center_axle_z=round(GROUND_Z_MAIN+_mt[0]/2, 3),
            nose_strut_top=(8.88, -2.45), main_strut_top=(30.57, -1.72), center_strut_top=(31.81, -2.55),      # (x aft, z) hinges as built
            nose_compression=.40, main_compression=.50, center_compression=.27,                                  # the leg hangs this much longer in the air [photo +-.1]. FULL travel is not known
            nose_retracts='forward', main_retracts='inboard', center_retracts='forward',                         # [estimated], DC-10 type: check on photos
            bogie_tilt_deg=0, center_wheels=2,                                                                    # [photo +-3] wing bogies level with the body in the air
            ground_z_nose=GROUND_Z_NOSE, ground_z_main=GROUND_Z_MAIN)


def ground_z(x_ref):
    """model Z of the runway under a station with the body level in the model"""
    return GROUND_Z_NOSE+(GROUND_Z_MAIN-GROUND_Z_NOSE)*(x_ref-GEAR['nose_x'])/(GEAR['main_x']-GEAR['nose_x'])


# ------------------------------------------------------------------ hose station and hose [photo]. On the body: no bend. STARBOARD = NEGATIVE Y
_x = R('hose.exit'); _h = _all('hose'); _ca = radians(12)
CDS = dict(
    exit=P(_x['x'], _x['y'], _x['z']),                       # CONTRACT (fuselage family AND hose stage): center of the collar's rear lip. x +-.25, z +-.1, y -0.9 .. -1.5 (weakest)
    axis=(-cos(_ca), 0.0, -sin(_ca)),                        # unit vector the hose runs out along, 12 deg DOWN: DECISION +-8, the slope of the first 5 m of trailed hose
    clear_radius=.26, tunnel_radius=.26,                     # DECISION: opening .55 +-.1 across [photo] less the wall. Nothing may cross this cylinder ...
    depth=1.60, tunnel_depth=1.60,                           # ... for this far forward of exit along -axis. DECISION: folded basket .8 + coupling and first hose; ends .15 beside the operator's recess
    collar=dict(outer_radius=.30, proud=.09),                # [photo +-.1] a short bare-metal collar: its LOWER edge stands proud of the skin, its upper edge is flush
    plate=dict(x=(43.65, 44.70), y=(-.50, -1.35)),           # [photo +-.2] the flat square panel around it
    stow_inside=.25, stow_ring_d=.35)                        # [photo] stowed: the basket's RIM ring sits .25 inside exit, .35 across, ribs and coupling forward of it; no door
_rim = (_h['curve'][-1][0], _h['curve'][-1][1])              # (21.74 aft, 3.93 down)
HOSE = dict(
    connector='Drogue1', reel=42, swing=(43, 44), lamp=72, wave=(950, 951, 952),      # DCS wiring, one basket. no signal lamps were found on any photo, so 72 drives nothing
    trail_max=_h['trail_max'],                               # 22.2 +-.6 exit to basket RIM along the hose
    basket_aft=_h['drogue_from_exit_aft'], basket_down=_h['drogue_from_exit_down'],      # RIM: 21.7 +-.4 aft, 3.9 +-.3 down [ONE photo, 1985, speed unknown]
    drogue_length=_h['drogue_length'], coupling_length=_h['coupling_length'],            # .80 = coupling front (where the black hose ends) to RIM; .30 of it is the white dome
    rim_to_connector=round(_h['drogue_length']-_h['coupling_length'], 3),                # .50: the connector (Drogue1, the Lua point) is at the basket's HUB, this far FORWARD of the measured rim
    basket_length=round(_h['drogue_length']-_h['coupling_length'], 3),                   # hub to rim (the .80 in REFERENCE.md includes the dome)
    basket_diameter=_h['drogue_diameter'], ribs=_h['ribs'], coupling_diameter=_h['coupling_diameter'], ferrule=_h['ferrule'], hose_diameter=_h['hose_diameter'],
    curve=[tuple(q) for q in _h['curve']],                   # free trail (aft, down) of exit; LAST point = the rim
    white_bands=_h['white_bands'], canopy=_h['canopy'],      # at = meters FORWARD of the hose's end at the coupling, w = width. Counted from the BASKET, not from the exit
    contact=[(c['photo'], c['aft'], c['down']) for c in _h['contact_positions']],        # RIM from exit with a receiver plugged in, nine photos
    contact_aft=(15.4, 18.3), contact_down=(2.3, 4.5))       # +-.4


def basket_rim_point(side='center'):
    """model point of the basket's RIM (its open rear edge), hose fully out = what the photo measures. +-0.4 m along, +-0.3 m down, sideways as CDS exit"""
    e = CDS['exit']; return (round(e[0]-HOSE['basket_aft'], 3), e[1], round(e[2]-HOSE['basket_down'], 3))


def basket_point(side='center'):
    """model point of the CONNECTOR (basket hub), hose fully out (reel 1, no swing) = Drogue1 = the Lua refueling point:
    basket_rim_point() moved HOSE['rim_to_connector'] forward along the hose, which is LEVEL at the basket [photo]. `side` is ignored: one hose"""
    x, y, z = basket_rim_point(); return (round(x+HOSE['rim_to_connector'], 3), y, z)


def contact_rim_point(i):
    """model point of the RIM in in-contact photo i of HOSE['contact']; the hub is about rim_to_connector forward of it"""
    _, a, d = HOSE['contact'][i]; e = CDS['exit']; return (round(e[0]-a, 3), e[1], round(e[2]-d, 3))


HOSE['basket'] = basket_point(); HOSE['center'] = HOSE['C'] = HOSE

# ------------------------------------------------------------------ boom [photo +-0.12], STOWED, static: fuselage family, no animation
_b = _all('boom'); _bf, _be = _b['fins'], _b['elevator']
BOOM = dict(_b, pivot=P(_b['pivot']['x'], 0.0, _b['pivot']['z']), end=P(_b['tail_end']['x'], 0.0, sum(_b['tail_end']['z'])/2), stow_deg=_b['stowed_angle_deg'],      # rises 14.5 deg aft
            shell_d=_b['shell_diameter'], bottom=[tuple(q) for q in _b['bottom']], top=[tuple(q) for q in _b['top']], width=[tuple(q) for q in _b['width']],      # (x aft, z) and (x aft, full width)
            # fins: x aft at the bottom and at the top, z range; they LEAN IN at the top (28 +-8 deg). Elevator halves rise outboard from the boom to the fins
            h_tail=dict(fin_x_bottom=tuple(_bf['x_bottom']), fin_x_top=tuple(_bf['x_top']), fin_z=tuple(_bf['z']), fin_y_top=_bf['y_top'], fin_y_bottom=_bf['y_bottom'], fin_thickness=_bf['thickness'],
                        elevator_x=tuple(_be['x']), elevator_z_root=_be['z_root'], elevator_z_tip=_be['z_tip'], elevator_y=_be['half_span']))

# ------------------------------------------------------------------ BOOM TYPE: second aircraft type with the boom live and the hose stowed, static
# In DCS a tanker is boom OR hose, and 42 / 43 / 44 mean another thing on each: own type, own .edm. The receiver's receptacle meets the nozzle at
# 42 = 0.9, 43 = 0; the refueling point of the Lua entry lies (+2.130, +1.988) from that place.
TYPE_NAME_BOOM, SHAPE_NAME_BOOM = 'V224_KC10A_BOOM', 'v224_kc10a_boom'
BOOM_RIG = dict(
    pivot=BOOM['pivot'],                                         # (-15.55, 0, -2.25) [photo +-0.1, six side fits]
    stowed_up_deg=14.0,                                          # the TELESCOPE's axis above level, stowed. The shell measures 14.5 +-0.7 [photo]; 14.0 is the line that keeps the tube inside the bent shell over its whole travel
    lower=dict(value=42, v0=0.0, v1=0.7, down_deg=30.86),        # 0 -> 0.7: down to 30.86 below level; the nozzle, .30 m above the axis, is then 29.75 below level as seen from the pivot at 0.9. Real nominal 30, limits 20 .. 40
    telescope=dict(value=42, v0=0.741, v1=1.0, travel=6.40),     # 6.40 m = 21 ft, the real boom's largest working extension (range 6 .. 21 ft); 3.93 m out at contact, on photos 3.5 and 4.5
    pitch=dict(value=43, deg_per_unit=12.5),                     # + = up: 18 .. 43 deg down, covers the real 20 .. 40
    side=dict(value=44, deg_per_unit=12.5, axis_tilt_deg=10.0),  # + = to the RIGHT. Real limits +-25 deg; 12.5 per unit is what the released model uses
    side_real=dict(value=44, deg_per_unit=25.0, axis_tilt_deg=10.0),      # the real +-25 deg, add_boom.py --variant side_real. Clearances are checked for both
    # H tail [photos: side_left_f22_boom, boom_tail_open_travis]: the whole elevator turns and keeps level with the airflow whatever the boom does. hinge: x aft of the nose, z [guess: 35 % chord]. cmd = angle beyond level that lifts / pushes the boom [guess]
    tail=dict(hinge_x=52.65, hinge_z=.62, elevator_cmd_deg=3.0, rudder_cmd_deg=3.0),
    director=dict(left=73, right=74, bands=(0.01, 0.2, 0.4, 0.6, 0.8, 1.01),      # five lamps per belly strip, 0 = dark. 73 lights lamp 1 (FRONT) in the first band .. lamp 5; 74 runs the other way (rear first)
                  at=dict(L=(.229, .354, .500, .646, .771), R=(.218, .359, .500, .641, .782))),      # lamp centers as shares of the strip's length from its front end = the painted lenses (paint_kc10.paint_director)
    refuel_point_dcs=(-26.79, -7.90, 0.0),                       # contact place (-28.92, -9.89) minus (-2.130, -1.988)
    connectors=dict(nozzle='AIR_REFUELING_BOOM', joint='AIR_REFUELING_BOOM_JOINT'),
    tube_length=7.30)                                            # nozzle end to the hidden front end: travel + 0.9
BOOM_VALUES = {BOOM_RIG[k]['value'] for k in ('lower', 'telescope', 'pitch', 'side')} | {BOOM_RIG['director']['left'], BOOM_RIG['director']['right']}      # what the boom type keys instead of the hose's values

# ------------------------------------------------------------------ lights, markings, colors
LIGHTS, MARKINGS, COLORS = _all('lights'), _all('markings_87_0119'), DIMS['colors']

# ------------------------------------------------------------------ names, budgets
SHAPE_NAME = 'v224_kc10a'; TYPE_NAME = 'V224_KC10A'; MATERIAL = 'Airframe'
BUDGET = dict(fuselage=16000, wing=20000, tail=11000, engines=13000, gear=17000)      # triangles, closest version
HOSE_BUDGET = 8000                            # built by the hose stage
COLLISION_SHELLS = ['COCKPIT', 'FUSELAGE_TOP', 'FUSELAGE_BOTTOM', 'TAIL_BOTTOM', 'WING_L_IN', 'WING_R_IN', 'WING_L_OUT', 'WING_R_OUT', 'ENGINE_L_VNUTR', 'ENGINE_R_VNUTR',
                    'ENGINE_L_VNESHN', 'FIN_L_BOTTOM', 'STABILIZER_L_IN', 'STABILIZER_R_IN', 'FRONT_GEAR_BOX', 'LEFT_GEAR_BOX', 'RIGHT_GEAR_BOX']      # = entry.lua; ENGINE_L_VNESHN = the TAIL engine
VIEW = dict(wingtip=(X(40.4), HALF_SPAN, round(wing_z(HALF_SPAN), 2)), wing_root=(X(26.0), 3.0, -1.6), nose=(X(2.5), 0.0, -.1), tail=(X(50.0), 0.0, 6.0),
            boom=(X(48.0), 0.0, -1.1))        # cameras only: keep fixed once rounds are compared


def lua_model():
    """points for the MODEL table of entry.lua, DCS axes, its own field names. Strokes: GEAR[..._compression] is the second number; full travel was not measured.
    crew and *_fire are placements by eye inside the real cockpit / wing / station [estimated].
    wing_span is Boeing's figure, 50.39; entry.lua has the Air Force's, 50.41 (ref/REFERENCE.md, section 1)."""
    r = lambda p: tuple(round(v, 3) for v in dcs(*p)); w = lambda y: P(wing_x(y)[0]+.4*(wing_x(y)[1]-wing_x(y)[0]), -y, wing_z(y)-.05)
    return dict(drogue_point=r(basket_point()), nose_depth=-GROUND_Z_NOSE, main_depth=-GROUND_Z_MAIN, nose_x=round(X(GEAR['nose_x']), 3), main_x=round(X(GEAR['main_x']), 3), main_z=GEAR['main_y'],
                center_x=round(X(GEAR['center_x']), 3), nose_wheel_d=GEAR['nose_tire'][0], main_wheel_d=GEAR['main_tire'][0],
                nozzles=[r(ENGINES[0]['exit']), r(ENGINES[1]['exit']), r(TAIL_ENGINE['exit'])], nozzle_d=ENGINE['exit_d'],
                engine_fire=[r(P(ENGINE['lip_x']+2.5, -ENGINE['y'], ENGINE['axis_z'])), r(P(50.0, 0.0, 4.5))],      # the last one is the middle of the pair at the tail engine; the definition has one 0.60 m to each side
                wing_tip_pos=r(P(40.4, -HALF_SPAN, wing_z(HALF_SPAN))), wing_root_fire=r(w(4.0)), wing_mid_fire=r(w(9.0)), belly_fire=r(P(28.0, 0.0, -1.8)),
                crew=[r(P(2.75, .55, .95)), r(P(2.75, -.55, .95)), r(P(3.9, -.5, .95)), r(P(40.6, 0.0, -2.35))], length=LENGTH, height=HEIGHT, wing_span=R('overall.span'))


def mac_quarter():
    """(x aft of the nose of 25 % MAC, MAC) of the planform table, centerline to tip"""
    a = m = mx = 0.0; n = 4000
    for i in range(n):
        y = (i+.5)*HALF_SPAN/n; l, t = wing_x(y); c = t-l; a += c; m += c*c; mx += c*(l+.25*c)
    return mx/a, m/a


def hose_z_line(n=40):
    """trailed hose as (x aft, z) points"""
    c = HOSE['curve']; e = CDS['exit']; return [(NOSE_X-e[0]+a+(b-a)*i/n, e[2]-(u+(v-u)*i/n)) for (a, u), (b, v) in zip(c, c[1:]) for i in range(n)]


def self_check():
    """prints the table; returns the number of failed rows"""
    f = lambda p: '(%.2f, %.2f, %.2f)' % tuple(p); bad = [0]

    def row(name, text, ok=True): bad[0] += not ok; print('%-4s %-22s %s' % ('ok' if ok else 'BAD', name, text))
    qx, mac = mac_quarter(); share = (GEAR['main_x']-NOSE_X)/(GEAR['main_x']-GEAR['nose_x']); pc = 25+100*(NOSE_X-qx)/mac
    row('origin', '%.2f m aft of the nose: nose gear %.1f %%, %.0f %% MAC (25 %% MAC at %.2f, MAC %.2f)' % (NOSE_X, share*100, pc, qx, mac), .05 <= share <= .12 and 8 < pc < 40)
    plug = NOSE_X-TAIL_ENGINE['plug_tip'][0]; row('length', '%.2f printed, tail engine plug at %.2f' % (LENGTH, plug), abs(plug-LENGTH) < .05)
    end = NOSE_X-BOOM['end'][0]; row('length with boom', '%.2f; body alone ends at %.2f' % (end, TAIL_CONE_END_X), abs(end-LENGTH_WITH_BOOM) < .15 and TAIL_CONE_END_X < LENGTH)
    row('span', '%.2f, printed %.2f; tailplane %.2f, printed %.2f; no winglets' % (2*HALF_SPAN, R('overall.span'), 2*TAILPLANE_HALF_SPAN, TAILPLANE['span']), abs(2*HALF_SPAN-R('overall.span')) < .06 and WING_PLANFORM[-1]['y'] == HALF_SPAN)
    h = FIN_TOP-ground_z(53.0); row('height', '%.2f fin tip over the ground line, %.2f published' % (h, HEIGHT), abs(h-HEIGHT) < .15)
    e = max(abs(hypot(y, z)-FUSE_R) for y, z in R('fuselage.section')); row('body section', 'circle of radius %.2f within %.0f mm' % (FUSE_R, e*1000), e < .01)
    e = max(max(abs(body_z_top(p['x'])-p['z_top']), abs(body_z_bottom(p['x'])-p['z_bot']), abs(body_half_width(p['x'])-p['half_width'])) for p in NOSE_PROFILE+AFT_PROFILE); row('body functions', 'through every table row within %.0f mm' % (e*1000), e < .01)
    b = [GEAR[k+'_axle_z']-GEAR[k+'_tire'][0]/2 for k in ('nose', 'main', 'center')]; row('wheel bottoms', 'nose %.3f, wing %.3f, center %.3f on the ground line %.2f / %.2f' % (*b, GROUND_Z_NOSE, GROUND_Z_MAIN),
        abs(b[0]-GROUND_Z_NOSE) < .002 and abs(b[1]-GROUND_Z_MAIN) < .002 and abs(b[2]-b[1]) < .002)
    p = degrees(atan2(GROUND_Z_MAIN-GROUND_Z_NOSE, GEAR['main_x']-GEAR['nose_x'])); row('standing attitude', '%.2f deg nose-up' % p, abs(p) < .3)
    row('gear', 'nose X %+.2f, wing X %+.2f Y +-%.2f, center X %+.2f' % (X(GEAR['nose_x']), X(GEAR['main_x']), GEAR['main_y'], X(GEAR['center_x'])))
    y = HALF_SPAN; z = _row(WING_PLANFORM, y, 'z_qc'); row('wing tip', 'Z %+.2f flight, %+.2f drawn, %+.2f parked' % (wing_z(y), z, z+parked_z(y)))
    c = z-WING_PLANFORM[-1]['t_over_c']*WING_PLANFORM[-1]['chord']/2+parked_z(y)-GROUND_Z_MAIN; row('parked tip clearance', '%.2f, printed 4.37 .. 4.95' % c, 4.32 < c < 5.0)
    row('wing rise', ', '.join('y %.2f: %.2f (reference %.2f)' % (y, flex_z(y), r) for y, r in R('wing.flight_rise_at')), all(abs(flex_z(y)-r) < .12 for y, r in R('wing.flight_rise_at')))
    for e in ENGINES: row('engine %d' % e['number'], 'lip %s, exit %s' % (f(e['lip']), f(e['exit'])))
    row('engine 2 (tail)', 'lip %s, exit %s, plug %s' % (f(TAIL_ENGINE['lip']), f(TAIL_ENGINE['exit']), f(TAIL_ENGINE['plug_tip'])))
    g = min(t[2] for t in TAIL_ENGINE['profile'] if 43.2 < t[0] < 50.3)-max(body_z_top(43.2), 0); row('tail engine gap', '%.2f m from crown to cowl at the pylon' % g, .2 < g < 1)
    k, q = basket_point(), basket_rim_point(); row('hose exit', '%s   DCS %s, starboard' % (f(CDS['exit']), f(dcs(*CDS['exit']))), CDS['exit'][1] < 0 < dcs(*CDS['exit'])[2])
    row('basket connector', '%s   DCS %s' % (f(k), f(dcs(*k)))); row('basket rim', '%s, %.2f behind the connector' % (f(q), k[0]-q[0]), abs(k[0]-q[0]-HOSE['rim_to_connector']) < 1e-6)
    c = HOSE['curve']; arc = sum(hypot(q[0]-o[0], q[1]-o[1]) for o, q in zip(c, c[1:])); row('hose length', '%.1f along the measured curve, %.1f stated' % (arc, HOSE['trail_max']), abs(arc-HOSE['trail_max']) < .3)
    row('curve ends at the rim', '%.2f / %.2f against %.2f / %.2f' % (*_rim, HOSE['basket_aft'], HOSE['basket_down']), abs(_rim[0]-HOSE['basket_aft']) < .1 and abs(_rim[1]-HOSE['basket_down']) < .1)
    A = [a for _, a, _ in HOSE['contact']]; D = [d for _, _, d in HOSE['contact']]; row('contact range', 'rim %.1f .. %.1f aft, %.1f .. %.1f down in %d photos' % (min(A), max(A), min(D), max(D), len(A)), (min(A), max(A)) == HOSE['contact_aft'] and (round(min(D), 1), round(max(D), 1)) == HOSE['contact_down'])
    # tunnel: from .8 m inside on, the whole clear cylinder must be under the skin; clear of the operator's recess and of the boom's pivot fairing
    r = CDS['clear_radius']; yc = CDS['exit'][1]; line = lambda s: (NOSE_X-CDS['exit'][0]-s*cos(_ca), CDS['exit'][2]+s*sin(_ca)); worst = []
    for s in [.8+i*.05 for i in range(int((CDS['depth']-.8)/.05)+1)]:
        x, z = line(s); worst.append(min(z+r*sin(radians(a))-body_skin_z(x, yc+r*cos(radians(a))) for a in range(180, 361, 15)))
    row('tunnel in the body', 'clear radius %.2f over %.2f m; %.0f mm inside the skin from .8 m in' % (r, CDS['depth'], min(worst)*1000), min(worst) > .03)
    s0 = next((i*.01 for i in range(161) if line(i*.01)[1]-r > body_skin_z(line(i*.01)[0], yc)), 9); row('tunnel mouth', 'lower edge leaves the skin %.2f m ahead of exit and stands %.2f proud there' % (s0, body_skin_z(line(0)[0], yc)-(CDS['exit'][2]-r)), s0 < .8)
    x = line(CDS['depth'])[0]; w = _lin([(OPERATOR['recess_x'][0], OPERATOR['recess_half_width_front']), (OPERATOR['recess_x'][1], OPERATOR['recess_half_width_aft'])], x); g = min(-yc-r-w, -yc-r-R('boom.pivot_fairing')['half_width'])
    row('tunnel neighbors', '%.2f m beside the operator recess, %.2f beside the boom pivot fairing' % (-yc-r-w, -yc-r-R('boom.pivot_fairing')['half_width']), g > .04)
    ht = BOOM['h_tail']; hz = hose_z_line(); g = min(_lin(BOOM['bottom'], x)-z-HOSE['hose_diameter']/2 if x > 47 else hypot(max(_lin(BOOM['bottom'], x)-z, 0), abs(yc)-.3) for x, z in hz if 45.4 < x < 55.5)
    row('hose under the boom', '%.2f m at the tightest place; %.2f under the fins' % (g, ht['fin_z'][0]-_lin(hz, ht['fin_x_bottom'][0])), g > .5)
    g = min(_lin(BOOM['bottom'], 44+i*.1)-0 for i in range(1)); g = max(_lin(BOOM['top'], x)-body_z_bottom(x) for x in (46, 47, 48, 49, 50, 51)); row('boom against the belly', 'top edge up to %.2f m above the keel line (it lies in a shallow trough or touches: photos show a thin gap)' % g, g < .35)
    row('cells', '%d collision shells' % len(COLLISION_SHELLS), len(set(COLLISION_SHELLS)) == 17)
    print('Lua'); [print('   ', k, '=', v, *(['  Boeing; entry.lua has 50.41, Air Force'] if k == 'wing_span' else [])) for k, v in lua_model().items()]; return bad[0]


if __name__ == '__main__': sys.exit(1 if self_check() else 0)
