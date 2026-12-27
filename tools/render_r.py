# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Fixed-camera review renders of the KC-10A (whole aircraft or single parts), back faces culled like DCS.
blender -b FILE.blend -P render_r.py -- --out DIR [--tag r1] [--views all|name,name] [--clay] [--wire]
   [--only kc10_wing,kc10_engines] [--hide prefix,prefix] [--args "0=1,3=1,5=1"] [--png LIVERY.png] [--cull-show]
   [--cam "name=x,y,z:tx,ty,tz:lens"] [--res 1600x900] [--engine EEVEE|WORKBENCH|CYCLES] [--samples 32] [--layout FILE]
Files: DIR/[tag_]view.png. --args are DCS draw values laid over each view's own (gear down in the gear views and front34, up
elsewhere). --clay = gray + cavity, --wire = dark mesh lines on top, --cam adds a camera (with --views none: only that one),
view `demo` = whole scene from its bounding box, front left above. --cull-show paints back faces RED instead of hiding them:
any red = a normal pointing the wrong way or a hole. Cameras are placed from frame.py (layout.py, VIEW).
Runs headless with EEVEE, in Blender 4.5 and 5.x."""
import sys, os, math, time, bpy
from mathutils import Vector
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame
A = sys.argv[sys.argv.index('--')+1:]
def opt(k, d=None): return A[A.index(k)+1] if k in A else d
out = opt('--out'); tag = opt('--tag'); os.makedirs(out, exist_ok=True); sc = bpy.context.scene
RES = tuple(int(v) for v in opt('--res', '1600x900').split('x'))
UP, DOWN = frame.UP, frame.DOWN; L = frame.load(opt('--layout')); X = lambda aft: L.NOSE_X-aft
BM, BK, HX, WT, EN, TE, NG, MG, CG, WR, NS, TL = (Vector(L.VIEW[k]) for k in ('boom', 'basket', 'hose_exit', 'wingtip', 'engine', 'tail_engine', 'nose_gear', 'main_gear', 'center_gear', 'wing_root', 'nose', 'tail'))
aft = min(X(L.LENGTH), BK.x-1); W = L.NOSE_X-aft; MX = (L.NOSE_X+aft)/2; H = L.HALF_SPAN*2; FIT = max(W*16/9, H)*1.06
z0 = L.FDL_Z; ZM = z0+.5; v = lambda *a: Vector(a)
far = lambda w, d: 36*d/w                                   # lens (36 mm sensor) that shows w meters across at distance d
V = {  # name: (camera, target, lens mm on a 36 mm sensor, args)
    'receiver': (BK+v(-20, 0, -1), BK.lerp(HX, .35), 30, {}),                      # the receiver pilot behind the centerline basket: basket, hose, aft belly
    'receiver_close': (BK+v(-6, .5, -.5), BK, 35, {}),
    'receiver_wait': (WT+v(-25, 0, 0), (WT.x, 6, WT.z), 28, {}),                  # waiting off the left wing, level
    'hose_station': (HX+v(-7, 1.5, -3.5), HX.lerp(BM, .4)+v(0, 0, .3), 36, {}),   # hose exit and stowed boom from below and behind
    'basket_close': (BK+v(-2.2, 2.2, -.8), BK, 45, {}),
    'boom_stowed': (BM+v(-9, 8, -4), BM+v(-2, 0, .2), 36, {}),
    'front34': ((X(-24), 31, z0+8), (X(22), 2, z0-.4), 36, DOWN),
    'rear34_left_low': ((X(84), 30, z0-12), (X(34), 3, z0-.5), 38, {}),
    'side_left': ((MX, 150, ZM), (MX, 0, ZM), far(W*1.07, 150), {}),
    'top': ((MX, 0, 200), (MX, 0, 0), far(FIT, 200), {}),
    'underside': ((MX, 0, -200), (MX, 0, 0), far(FIT, 200), {}),
    'front': ((X(-150), 0, ZM), (X(0), 0, ZM), far(H*1.2, 170), DOWN),
    'gear_nose': (NG+v(6, 5, -.2), NG+v(0, 0, .4), 42, DOWN),
    'gear_main_left': (MG+v(-7, 7, -.8), MG+v(0, -.4, .5), 42, DOWN),
    'gear_center': (CG+v(-6, 5, -.6), CG+v(0, 0, .6), 42, DOWN),
    'engine_left': (EN+v(8, 5, -.4), EN+v(-1, 0, .1), 40, {}),
    'engine_left_rear': (EN+v(-9, 5, -3), EN+v(1, 0, 0), 36, {}),
    'engine_tail': (TE+v(13, 7, 1.0), TE+v(-4.5, 0, .1), 38, {}),                  # the intake at the fin base from the front quarter
    'engine_tail_rear': (TE+v(-17, 7, 1.5), TE+v(-3, 0, .1), 36, {}),
    'nose_close': (NS+v(8, 7, 1), NS+v(-1.5, 0, 0), 40, {}),
    'tail_close': (TL+v(-10, 30, -1), TL, 38, {}),
    'wing_root_left': (WR+v(-14, 12, -6), WR, 34, {}),
}

# ---- images: the blends may hold paths of another machine; look beside the blend and beside --png
png = opt('--png'); here = os.path.dirname(bpy.data.filepath)
for im in bpy.data.images:
    if im.source != 'FILE' or im.packed_file: continue
    base = im.filepath.replace('\\', '/').rsplit('/', 1)[-1]
    c = [os.path.join(d, base) for d in (here, os.path.dirname(os.path.abspath(png)) if png else here)]
    c = [f for f in c if f and os.path.exists(f)]
    if c: im.filepath = os.path.abspath(c[0]); im.reload()
    elif not os.path.exists(bpy.path.abspath(im.filepath)): print('MISSING IMAGE', im.name, im.filepath)
if png:
    m = bpy.data.materials.get('Airframe')
    if not m: raise SystemExit('--png: no material "Airframe" in this file')
    T = [n for n in m.node_tree.nodes if n.type == 'TEX_IMAGE']
    b = [n for n in T if any('Color' in l.to_socket.name and 'ormal' not in l.to_node.name for l in n.outputs['Color'].links)] or T
    if not b: raise SystemExit('--png: material "Airframe" has no image node')
    b[0].image = bpy.data.images.load(os.path.abspath(png))

# ---- DCS values
Z = frame.Poser(opt('--only', ''), opt('--hide', '')); OBJ, BASE, WIRES, pose = Z.obj, Z.base, Z.wires, Z.pose

# ---- materials: culling on; clay = one gray with ambient-occlusion cavity
SHOW = '--cull-show' in A
for m in bpy.data.materials: m.use_backface_culling = not SHOW
def flat(name, col, clay):
    m = bpy.data.materials.new(name); m.use_nodes = True; m.use_backface_culling = not (SHOW and clay); m.diffuse_color = (*col, 1)
    t = m.node_tree; p = next(n for n in t.nodes if n.type == 'BSDF_PRINCIPLED'); p.inputs['Base Color'].default_value = (*col, 1)
    p.inputs['Roughness'].default_value = .42 if clay else 1
    if clay:
        a = t.nodes.new('ShaderNodeAmbientOcclusion'); a.inputs['Distance'].default_value = .45; a.inputs['Color'].default_value = (*col, 1)
        t.links.new(a.outputs['Color'], p.inputs['Base Color'])
        if SHOW:
            g = t.nodes.new('ShaderNodeNewGeometry'); e = t.nodes.new('ShaderNodeEmission'); e.inputs['Color'].default_value = (1, 0, 0, 1); x = t.nodes.new('ShaderNodeMixShader')
            o = next(n for n in t.nodes if n.type == 'OUTPUT_MATERIAL'); t.links.new(g.outputs['Backfacing'], x.inputs[0]); t.links.new(p.outputs[0], x.inputs[1]); t.links.new(e.outputs[0], x.inputs[2]); t.links.new(x.outputs[0], o.inputs[0])
    return m
if '--clay' in A or SHOW:
    g = flat('_clay', (.23, .23, .23), True)
    for o in OBJ:
        if o.type != 'MESH' or BASE[o.name]: continue
        if o.data.users > 1: o.data = o.data.copy()
        o.data.materials.clear(); o.data.materials.append(g)
if '--wire' in A:
    k = flat('_wire', (.01, .01, .012), False)
    for o in OBJ:
        if o.type != 'MESH' or BASE[o.name]: continue
        w = bpy.data.objects.new('_w_'+o.name, o.data.copy()); w.data.materials.clear(); w.data.materials.append(k); sc.collection.objects.link(w)
        w.parent = o; md = w.modifiers.new('w', 'WIREFRAME'); md.use_even_offset = False; md.offset = 0; WIRES.append((w, o))

# ---- engine, light, camera
E = opt('--engine', 'EEVEE').upper(); r = sc.render
if E == 'CYCLES':
    r.engine = 'CYCLES'; sc.cycles.device = 'CPU'; sc.cycles.samples = int(opt('--samples', '16')); sc.cycles.use_denoising = False
    print('NOTE: Cycles ignores back-face culling; use EEVEE to judge normals')
elif E == 'WORKBENCH': r.engine = 'BLENDER_WORKBENCH'; sc.display.shading.show_backface_culling = True; sc.display.shading.show_cavity = True
else:
    r.engine = 'BLENDER_EEVEE_NEXT' if bpy.app.version < (5, 0, 0) else 'BLENDER_EEVEE'; sc.eevee.taa_render_samples = int(opt('--samples', '32'))
r.resolution_x, r.resolution_y = RES; r.resolution_percentage = 100; r.image_settings.file_format = 'PNG'; r.film_transparent = False
sc.view_settings.view_transform = 'Standard'; sc.view_settings.look = 'None'; sc.view_settings.exposure = 0; sc.view_settings.gamma = 1
w = bpy.data.worlds.new('_sky'); sc.world = w; w.use_nodes = True; t = w.node_tree; bg = next(n for n in t.nodes if n.type == 'BACKGROUND')
tc = t.nodes.new('ShaderNodeTexCoord'); sx = t.nodes.new('ShaderNodeSeparateXYZ'); mr = t.nodes.new('ShaderNodeMapRange'); cr = t.nodes.new('ShaderNodeValToRGB')
mr.inputs['From Min'].default_value = -1; mr.inputs['From Max'].default_value = 1
cr.color_ramp.elements[0].color = (.20, .22, .24, 1); cr.color_ramp.elements[1].color = (.16, .27, .46, 1)
e = cr.color_ramp.elements.new(.5); e.color = (.42, .48, .55, 1)
t.links.new(tc.outputs['Generated'], sx.inputs[0]); t.links.new(sx.outputs['Z'], mr.inputs['Value']); t.links.new(mr.outputs[0], cr.inputs[0]); t.links.new(cr.outputs[0], bg.inputs['Color'])
bg.inputs['Strength'].default_value = .75
for o in list(bpy.data.objects):
    if o.type == 'LIGHT': o.hide_render = True
def sun(d, e, shadow):      # d = direction the light travels
    s = bpy.data.objects.new('_sun', bpy.data.lights.new('_sun', 'SUN')); s.data.energy = e; s.data.angle = .02; s.data.use_shadow = shadow
    s.rotation_euler = Vector(d).to_track_quat('-Z', 'Y').to_euler(); sc.collection.objects.link(s)
sun((-.45, -.55, -.75), 4.2, True); sun((.55, -.6, .42), 2.3, False); sun((-.6, .5, .25), .7, False)
cam = bpy.data.objects.new('_cam', bpy.data.cameras.new('_cam')); sc.collection.objects.link(cam); sc.camera = cam
cam.data.sensor_width = 36; cam.data.clip_start = .2; cam.data.clip_end = 1000
extra = frame.parse_args(A)
names = opt('--views', 'all'); names = list(V) if names == 'all' else [] if names == 'none' else names.split(',')
for i, a in enumerate(A):
    if a == '--cam':
        n, s = A[i+1].split('='); c, tg, l = s.split(':'); V[n] = (tuple(map(float, c.split(','))), tuple(map(float, tg.split(','))), float(l), {}); names.append(n)
if 'demo' in names:
    pose({**UP, **extra}); P = [o.matrix_world @ Vector(c) for o in OBJ if o.type == 'MESH' and not o.hide_render for c in o.bound_box]
    lo, hi = (Vector([f(p[k] for p in P) for k in range(3)]) for f in (min, max)); R = (hi-lo).length/2
    V['demo'] = ((lo+hi)/2+Vector((.75, .45, .5)).normalized()*R*3.0, (lo+hi)/2, 50, {})
bad = [n for n in names if n not in V]
if bad: raise SystemExit(f'unknown views {bad}; have {list(V)}')
for n in names:
    loc, tg, lens, a = V[n]; loc, tg = Vector(loc), Vector(tg); t0 = time.time(); pose({**UP, **a, **extra})
    d = tg-loc; cam.location = loc; cam.data.lens = lens
    # straight down / up: nose at the top of the picture, span across the 16:9 frame
    if abs(d.normalized().z) > .999:
        cam.rotation_euler = (0, 0, -math.pi/2) if d.z < 0 else (math.pi, 0, math.pi/2)
    else: cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    for wo, _ in WIRES: wo.modifiers['w'].thickness = max(.0006, d.length*36/lens/RES[0]*.9)
    r.filepath = os.path.join(os.path.abspath(out), (tag+'_' if tag else '')+n+'.png'); bpy.ops.render.render(write_still=True)
    print(f'VIEW {n} {time.time()-t0:.1f} s', flush=True)
