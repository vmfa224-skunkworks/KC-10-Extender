# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A external lights on the finished skin: lens geometry, and the one place that says where every light sits.
Stage:   blender -b IN.blend -P stages/lights_kc10.py -- --out OUT.blend
         after add_hose.py, before the fake-light stage. Writes OUT_lights.json for add_fake_lights.py,
         refreshes stages/lights_kc10.json and writes kc10_lights.png (64 x 16, four colors) beside OUT.
Import:  points() / connectors() / fake_lights() (build_kc10.py uses them, so connectors, lenses and sprites always agree).
Sprites, everything steady all the time, seen to 10 km. Far lights: luminance 50 everywhere, smallest size on screen 4.6 px nav / 5 px strobes and beacons, so that they do
not merge into one bright spot at a distance. No hose signal lamps: none in any photo.
Values: 209 / 208 = left / right landing light lens lit. Nothing else is keyed here.
Blender axes: +X forward, +Y left, +Z up. Reasons for the places: NOTES.md, section Lights."""
import sys, os, math, json
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
for p in (ROOT, os.path.join(ROOT, 'tools')):
    if p not in sys.path: sys.path.insert(0, p)
sys.dont_write_bytecode = True
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import rlib as R, layout as L

BODY, WING, FIN = 'kc10_fuselage_body', 'kc10_wing_panelL', 'kc10_tail_fin'
PROUD, FAKE_PROUD = 0.020, 0.050                    # connectors / fake lights stand this far off the glass
NAV = (39.02, 25.06, 45)                            # x_ref, y in the cut front corner of the tip (bare corner piece in the photos), look direction (deg outboard of forward)
REAR_Y = 24.95                                      # white rear light at the aft end of the tip: NOT seen in a photo, usual place on this type
TOP_X = L.LIGHTS['beacon_crown']['x']               # 24.4 [photo +-.5]; glass covers the housing of part_fuselage
BELLY_X = L.LIGHTS['beacon_belly']['x']             # 18.0 [by eye +-1]; not seen in the photos, so part_fuselage has no housing
TAIL_X = 51.45                                      # on top of the body's end under the tail engine: a GUESS, no photo shows a tail light
STROBE_X = 52.35                                    # fin tip, ahead of the rudder hinge: a GUESS
LAND = (L.LIGHTS['landing_wing_root']['x'], L.LIGHTS['landing_wing_root']['z'])      # small round lamp on the body just ahead of the wing root, seen lit (86-0037_takeoff.jpg, 87-0119_a.jpg)
SPOT_DOWN = 6.0                                     # landing light axis, deg below forward
mir = lambda v: Vector((v.x, -v.y, v.z))


class Skin:
    def __init__(s, name):
        o = bpy.data.objects[name]; s.name = name; s.V = [o.matrix_world @ v.co for v in o.data.vertices]
        s.t = BVHTree.FromPolygons(s.V, [tuple(p.vertices) for p in o.data.polygons])

    def hit(s, o, d):
        d = Vector(d); p, n, _, _ = s.t.ray_cast(Vector(o), d)
        if p is None: raise RuntimeError(f'lights: ray from {tuple(o)} along {tuple(d)} misses {s.name}')
        return p, n if n.dot(d) < 0 else -n

    def corner(s, x, y, deg):
        """outermost skin point near (x, y) in the level direction deg outboard of forward, and that direction"""
        a = math.radians(deg); d = Vector((math.cos(a), math.sin(a), 0)); best = None; z = [v.z for v in s.V if abs(v.y-y) < .4]; lo, hi = min(z)-.02, max(z)+.02
        for i in range(201):
            h = s.t.ray_cast(Vector((x, y, lo+(hi-lo)*i/200))+d*2, -d)[0]
            if h is not None and (best is None or h.dot(d) > best.dot(d)): best = h
        return best, d


def points():
    """name -> (point on the skin or housing, outward normal, long direction)"""
    b, w, c = (Skin(n) for n in (BODY, WING, FIN)); P = {}; F, U = Vector((1, 0, 0)), Vector((0, 0, 1)); x = L.X
    p, d = w.corner(x(NAV[0]), NAV[1], NAV[2]); P['nav_red'] = (p, d, U.cross(d))
    q, n = b.hit((x(LAND[0]), 8, LAND[1]), (0, -1, 0)); P['landingL'] = (q, n.normalized(), F)
    te = [v for v in w.V if abs(v.y-REAR_Y) < .12]; k = min(v.x for v in te); te = [v for v in te if v.x < k+.03]; P['nav_rearL'] = (Vector((k, REAR_Y, sum(v.z for v in te)/len(te))), -F, U.cross(F))
    for n in ('nav_red', 'landingL', 'nav_rearL'): P['nav_green' if n == 'nav_red' else n[:-1]+'R'] = tuple(mir(v) for v in P[n])
    for n, k, q, d in (('strobe_fin', c, STROBE_X, -1), ('beacon_top', b, TOP_X, -1), ('beacon_belly', b, BELLY_X, 1), ('nav_white', b, TAIL_X, -1)):
        p, m = k.hit((x(q), .002, -13*d), (0, 0, d)); P[n] = (Vector((p.x, 0, p.z)), Vector((m.x, 0, m.z)).normalized() if k is b else U, F)
    return P


BANO = dict(BANO_0='nav_white', BANO_1='nav_red', BANO_2='nav_green', BANO_3='strobe_fin', BANO_4='beacon_belly', BANO_5='beacon_top', MAIN_SPOT_PTR='landingL', RESERV_SPOT_PTR='landingR')
# where the glass stands high, connectors and sprites start from its top
TOPS = dict(beacon_top=.138, beacon_belly=.120, nav_white=.045, strobe_fin=.045, landingL=.030, landingR=.030)
def connectors(P=None):
    """connector name -> (position, rotation_euler). The connector stands PROUD of the skin, or of the glass where it is high."""
    P = P or points(); return {c: (P[n][0]+P[n][1]*(TOPS.get(n, 0)+PROUD), (0, math.radians(SPOT_DOWN), 0) if 'SPOT' in c else (0, 0, 0)) for c, n in BANO.items()}


LUM = 50
_spot = dict(minpx=4.6, maxdist=10000); _omni = dict(luminance=LUM, minpx=5.0, maxdist=10000)
_nav = dict(size=.80, luminance=LUM, cone=[45, 62], **_spot); _rear = dict(color='white', luminance=LUM, yaw=180, cone=[55, 72], **_spot)
def fake_lights(P=None):
    P = P or points(); at = lambda n: P[n][0]+P[n][1]*(TOPS.get(n, 0)+FAKE_PROUD); r4 = lambda v: [round(c, 4) for c in v]; rear = at('nav_rearL')
    S = [('red', at('nav_red'), dict(color='red', yaw=55, **_nav)), ('green', at('nav_green'), dict(color='green', yaw=-55, **_nav)),
         ('rear_l', rear, dict(size=.90, **_rear)), ('rear_r', mir(rear), dict(size=.90, **_rear)), ('white', at('nav_white'), dict(size=.75, **_rear)),
         ('strobe_fin', at('strobe_fin'), dict(color='white', size=1.96, **_omni)),
         ('beacon_belly', at('beacon_belly'), dict(color='red', size=1.54, **_omni)), ('beacon_top', at('beacon_top'), dict(color='red', size=1.54, **_omni))]
    return [dict(name='kc10_fl_'+n, pos=r4(p), **k) for n, p, k in S]


# ------------------------------------------------------------------ lens geometry
IMG = 'kc10_lights'; COL = [(255, 40, 28), (40, 255, 130), (255, 246, 226), (30, 31, 33)]         # red green white | dark fitting
SW = dict(red=.125, green=.375, white=.625, rim=.875)
LIP = .0015; ARCS = (24, 47, 69)
# half length, half width, height; bezel (width, depth below the point); sides; arcs; color; lit
_hs = (12, 30, 50, 70); _n = ((.085, .034, .034), (.006, .060), 16, ARCS); _r = ((.035, .022, .030), (.004, .040), 12, ARCS, 'white', 1); _l = ((.095, .095, .030), (.012, .050), 16, (32, 62), 'white', 0)
LENS = dict(nav_red=(*_n, 'red', 1), nav_green=(*_n, 'green', 1), nav_rearL=_r, nav_rearR=_r, strobe_fin=((.055, .026, .045), (.004, .060), 14, ARCS, 'white', 1),
            beacon_top=((.100, .100, .138), (.018, .020), 16, _hs, 'red', 1), beacon_belly=((.090, .090, .120), (.016, .020), 16, _hs, 'red', 1),
            nav_white=((.050, .040, .045), (.008, .030), 14, ARCS, 'white', 1), landingL=_l, landingR=_l)


def lens(name, p, n, along, size, rim, seg, arcs, key, mat, lift=0.0):
    """dome in a thin fitting; seg 4 = square window"""
    b = R.new(); n = n.normalized(); u = (along-n*along.dot(n)).normalized(); v = n.cross(u); a, c, h = size; rings = []; e, d = rim; q0 = .5 if seg == 4 else 0; p = p+n*lift
    for g, w, z in ((e, 1, -d), (0, 1, LIP), *((0, math.cos(math.radians(t)), LIP+(h-LIP)*math.sin(math.radians(t))) for t in arcs)):
        rings.append([b.verts.new(p+n*z+u*((a+g)*w*math.cos(math.tau*(i+q0)/seg))+v*((c+g)*w*math.sin(math.tau*(i+q0)/seg))) for i in range(seg)])
    top, foot, dark = b.verts.new(p+n*h), b.verts.new(p-n*d), set()
    for i in range(seg):
        j = (i+1) % seg; q = [b.faces.new((x[i], x[j], y[j], y[i])) for x, y in zip(rings, rings[1:])]; dark.update((q[0], b.faces.new((rings[0][j], rings[0][i], foot)))); b.faces.new((rings[-1][i], rings[-1][j], top))
        for r in rings[:2]: b.edges.get((r[i], r[j])).smooth = False
    R.fix_outward(b); uv = b.loops.layers.uv.new('UVMap')
    for f in b.faces:
        for l in f.loops: l[uv].uv = (SW['rim' if f in dark else key], .5)
    o = R.make_object(name.replace('kc10_lights_', 'kc10_test_'), b, mat); o.name = o.data.name = name; return o        # rlib knows no family `lights`


def glow(name, src=None, image=None, lit=True):
    """same texture as base color and emission. Finish stage: *Glow* = emissive from the base texture, 6.7"""
    m = src.copy() if src else bpy.data.materials.new(name); m.name = name; m.use_nodes = True; t = m.node_tree; p = next(n for n in t.nodes if n.type == 'BSDF_PRINCIPLED')
    i = next((n for n in t.nodes if n.type == 'TEX_IMAGE'), None) or t.nodes.new('ShaderNodeTexImage')
    if image: i.image = image; t.links.new(i.outputs['Color'], p.inputs['Base Color']); p.inputs['Roughness'].default_value = .2
    if lit: t.links.new(i.outputs['Color'], p.inputs['Emission Color' if 'Emission Color' in p.inputs else 'Emission']); p.inputs['Emission Strength'].default_value = 6.7
    return m


def main():
    A = sys.argv[sys.argv.index('--')+1:]; out = os.path.abspath(A[A.index('--out')+1]); os.makedirs(os.path.dirname(out), exist_ok=True); sc = bpy.context.scene; import frame
    if bpy.data.materials.get('LightGlow'): raise RuntimeError('this blend already has the lights')
    if not hasattr(bpy.types.Object, 'VISIBLE'): bpy.types.Object.VISIBLE = bpy.props.BoolProperty(default=True)      # machine without ED's add-on
    sc.frame_set(200); bpy.context.view_layer.update(); P = points(); made = []; where = {}
    im = bpy.data.images.new(IMG, 64, 16, alpha=False); im.colorspace_settings.name = 'sRGB'; im.pixels.foreach_set([c for _ in range(16) for k in range(64) for c in (*(q/255 for q in COL[k//16]), 1.0)])
    im.file_format = 'PNG'; im.filepath_raw = os.path.join(os.path.dirname(out), IMG+'.png'); im.save(); G, D = glow('LightGlow', image=im), glow('LightLens', image=im, lit=False)
    for n, (size, rim, seg, arcs, key, lit) in LENS.items():
        q = 'kc10_lights_'+n; o = lens(q+('_on' if lit else '_off'), *P[n], size, rim, seg, arcs, key, G if lit else D); made.append(o); where[o.name] = P[n][0]
        if n.startswith('landing'):                                 # lit glass 3 mm over the dark one, shown by the game's landing light value
            o = lens(q+'_on', *P[n], (size[0]*.94, size[1]*.94, size[2]), (0, .012), seg, arcs, key, G, .003); made.append(o); where[o.name] = P[n][0]; o.animation_data_create()
            for f, v in ((0, False), (104, False), (105, True), (200, True)): o.VISIBLE = v; o.keyframe_insert(data_path='VISIBLE', frame=f)
            o.animation_data.action.name = f'{209 if n.endswith("L") else 208}_{o.name}'
            for c in frame._fcurves(o.animation_data):
                for k in c.keyframe_points: k.interpolation = 'CONSTANT'
    rows = [R.check_object(o) for o in made]
    for o, r in zip(made, rows): c = where[o.name]; print(f'LIGHT {o.name:32} {r["tris"]:4} tris at ({c.x:.3f}, {c.y:.3f}, {c.z:.3f})')
    F = fake_lights(P); js = os.path.splitext(out)[0]+'_lights.json'
    for f in (js, os.path.join(HERE, 'lights_kc10.json')):
        with open(f, 'w') as h: h.write(json.dumps(F, indent=1)+'\n')
    print('LIGHTS', len(made), 'lenses,', sum(r['tris'] for r in rows), 'triangles;', len(F), 'fake lights ->', js)
    bpy.ops.wm.save_as_mainfile(filepath=out, relative_remap=True)


if __name__ == '__main__':
    try: main()
    except Exception as e:
        import traceback; traceback.print_exc(); print('LIGHTS ERROR', e); sys.stdout.flush(); os._exit(3)
