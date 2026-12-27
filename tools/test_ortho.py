# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Self test of ortho_check: a synthetic drawing (own scale and origin) against a box airplane with known errors.
blender -b --python-exit-code 1 -P test_ortho.py -- --tmp DIR [--python PROGRAM]      prints ORTHO TEST PASS"""
import sys, os, json, subprocess, bpy
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
import rlib as R
import frame
from mathutils import Vector
T = os.path.abspath(sys.argv[sys.argv.index('--tmp')+1]); os.makedirs(T+'/img', exist_ok=True); PPM, NX, FZ = 20.0, 11.0, 1.7      # NX / FZ: a frame unlike the real one
# wing nacelle and tail engine stations (y, lip x_aft, length, diameter, axis z); the tail engine sits on the fuselage crown, on the centerline
EP = {'engine': (8.0, 20.5, 6.2, 2.9, -2.4), 'tail_engine': (0.0, 39.0, 11.5, 2.8, 4.4)}; LEN, HS, FT = 55.35, 25.2, 13.1
open(T+'/layout.py', 'w').write(f'NOSE_X = {NX}\nFDL_Z = {FZ}\nGROUND_Z_MAIN = {FZ-4.6}\nLENGTH = {LEN}\nHALF_SPAN = {HS}\nFUSE_TOP = 3.0\nFIN_TOP = {FT}\nWING_PLANFORM = [dict(y=3.0, x_le=19.0, x_te=34.0), dict(y={HS}, x_le=33.0, x_te=36.5)]\nENGINE = dict(y=8.0, lip_x=20.5, axis_z={FZ-2.4}, length=6.2, diameter=2.9)\nTAIL_ENGINE = dict(y=0.0, lip_x=39.0, axis_z={FZ+4.4}, length=11.5, diameter=2.8)\n')
WING = [(19, 3.0), (33, HS), (36.5, HS), (34, 3.0)]; FIN = [(40, 3), (49, FT), (53, FT), (51, 3)]
draw = '''
import sys, json
from PIL import Image, ImageDraw
T, P, W, F, E, LEN, HS, FT = sys.argv[1], float(sys.argv[2]), json.loads(sys.argv[3]), json.loads(sys.argv[4]), json.loads(sys.argv[5]), *map(float, sys.argv[6:9])
def pic(n, size, o, polys):
    a, b = Image.new('RGB', size, 'white'), Image.new('L', size, 255)
    for q in polys:
        q = [(o[0]+P*x, o[1]-P*y) for x, y in q]; ImageDraw.Draw(a).polygon(q, fill=(226,)*3, outline=(0, 0, 0)); ImageDraw.Draw(b).polygon(q, fill=0)
    a.save(f'{T}/img/{n}.png'); b.save(f'{T}/img/{n}_sil.png')
box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
pic('side', (1250, 650), (50, 330), [box(0, -3, LEN, 3), F]+[box(x, z-d/2, x+L, z+d/2) for y, x, L, d, z in E])
pic('top', (1250, 1250), (50, 625), [box(0, -3, LEN, 3), W, [(x, -y) for x, y in W]]+[box(x, s*y-d/2, x+L, s*y+d/2) for y, x, L, d, z in E for s in ((1, -1) if y else (1,))])
pic('front', (1250, 650), (625, 330), [box(-3, -3, 3, 3), box(-HS, -.3, HS, .3), box(-.3, 2, .3, FT)]+[box(s*y-d/2, z-d/2, s*y+d/2, z+d/2) for y, x, L, d, z in E for s in ((1, -1) if y else (1,))])
'''
PY = frame.drawing_python(sys.argv[sys.argv.index('--python')+1] if '--python' in sys.argv else None); env = {k: v for k, v in os.environ.items() if not k.startswith('PYTHON')}
subprocess.run([PY, '-I', '-c', draw, T, str(PPM), json.dumps(WING), json.dumps(FIN), json.dumps(list(EP.values())), str(LEN), str(HS), str(FT)], check=True, env=env)
v = lambda n, o, a, b: dict(file=f'img/{n}.png', sil=f'img/{n}_sil.png', origin_px=o, x_axis=a, y_axis=b)
J = dict(px_per_m=PPM, side=v('side', [50, 330], 'x_aft', 'z'), top=v('top', [50, 625], 'x_aft', '-y_left'), front=v('front', [625, 330], 'y_left', 'z'))
open(T+'/ORTHO.md', 'w').write('synthetic\n```json\n'+json.dumps(J, indent=1)+'\n```\n')


def model(nose=0.0, tip=0.0, fin=0.0, eng=0.0):
    """nose: m cut off the nose; tip: m added to the span; fin: m added to the fin height; eng: left wing nacelle too long at its nose (the tail end hides under the wing in the top view)"""
    R.clear_scene(); X = lambda a: NX-a
    def box(name, x0, x1, y, z, w):
        b = R.new(); R.loft(b, [[Vector((X(x), y+p, FZ+z+q)) for p, q in R.rect(w, w)] for x in (x0, x1)], sharp=range(4)); R.make_object(name, b)
    box('kc10_fuselage_box', nose, LEN, 0, 0, 6.0)
    for s, n in ((1, 'L'), (-1, 'R')): y, lip, L, d, z = EP['engine']; box(f'kc10_engines_engine{n}', lip-(eng if s == 1 else 0), lip+L, s*y, z, d)
    y, lip, L, d, z = EP['tail_engine']; box('kc10_tail_engine', lip, lip+L, 0, z, d)
    W = [(x, y+tip*(y > 9)) for x, y in WING]; b = R.new(); R.loft(b, [[Vector((X(x), y, FZ+z)) for x, y in W] for z in (-.3, .3)]); R.make_object('kc10_wing_L', b, free=False); R.make_object('kc10_wing_R', R.mirrored(b))
    F = [(x, z+fin*(z > 5)) for x, z in FIN]; b = R.new(); R.loft(b, [[Vector((X(x), y, FZ+z)) for x, z in F] for y in (-.3, .3)]); R.make_object('kc10_tail_fin', b)
    box('kc10_hose_basket', 66, 68, -.6, -8.5, .9)       # a basket in trail is not in the drawings: ortho_check must hide the hose family
    R.check_scene(); bpy.ops.wm.save_as_mainfile(filepath=T+'/m.blend')


def run(*a):
    p = subprocess.run([bpy.app.binary_path, '-b', T+'/m.blend', '-P', H+'/ortho_check.py', '--', '--out', T+'/o', '--ref', T+'/ORTHO.md', '--layout', T+'/layout.py', '--python', PY, *a], capture_output=True, text=True)
    print('\n'.join(l for l in p.stdout.splitlines() if l.startswith(('view', 'side', 'top', 'front', 'ORTHO')))); assert p.returncode == 0, p.stdout[-2000:]+p.stderr[-2000:]
    return {(r['view'], r['region']): r for r in json.load(open(T+'/o/ortho_result.json'))}
own = [('side', 'nose'), ('side', 'fin tip'), ('top', 'nose'), ('top', 'wingtip'), ('top', 'wing leading edge'), ('front', 'fin tip'), ('front', 'wing'), ('front', 'wingtip')]
engines = [(v_, f'engine {s}') for v_ in ('top', 'front') for s in 'LR']+[('front', 'tail engine')]
near = lambda a, b: abs(a-b) < .08
model(); r = run(); assert all(r[k]['ok'] and r[k]['plus'] < .08 and r[k]['minus'] > -.08 for k in own+engines), {k: r.get(k) for k in own+engines}
assert r['side', 'engine']['ok'] and r['side', 'tail engine']['ok'], r
model(nose=.4, tip=-.5, fin=.3); r = run()
assert near(r['side', 'nose']['minus'], -.4) and near(r['top', 'nose']['minus'], -.4) and near(r['side', 'fin tip']['plus'], .3) and near(r['front', 'fin tip']['plus'], .3), r
assert near(r['front', 'wingtip']['minus'], -.5) and near(r['top', 'wingtip']['minus'], -.5) and not any(r[k]['ok'] for k in own[:4]), r
r = run('--only', 'kc10_wing'); assert set(k[1] for k in r if r[k]['judged']) <= {'wing', 'wingtip', 'wing leading edge', 'wing trailing edge'} and near(r['top', 'wingtip']['minus'], -.5), r
r = run('--only', 'kc10_wing_L'); assert near(r['top', 'wingtip']['minus'], -.5) and r['top', 'wingtip']['found'] > .9, r
model(eng=.4); r = run()
assert near(r['top', 'engine L']['plus'], .4) and not r['top', 'engine L']['ok'] and r['top', 'engine R']['ok'] and r['front', 'tail engine']['ok'], r
open(T+'/layout.py', 'a').write('def flex_z(y): return 1.2*(max(abs(y)-2, 0)/18)**2\n')     # flight shape: must be taken out again
fz = lambda y: 1.2*(max(abs(y)-2, 0)/18)**2
model(); [setattr(v, 'co', v.co+Vector((0, 0, fz(v.co.y)))) for n in 'LR' for v in bpy.data.objects['kc10_wing_'+n].data.vertices]
[setattr(v, 'co', v.co+Vector((0, 0, fz(8.0)))) for n in 'LR' for v in bpy.data.objects[f'kc10_engines_engine{n}'].data.vertices]; bpy.ops.wm.save_as_mainfile(filepath=T+'/m.blend')
r = run('--only', 'kc10_wing,kc10_engines', '--views', 'front'); assert all(r[k]['ok'] for k in [('front', 'wingtip')]+[k for k in engines if k[0] == 'front' and k[1] != 'tail engine']), r
r = run('--only', 'kc10_wing,kc10_engines', '--views', 'front', '--no-flex'); assert not r['front', 'wingtip']['ok'] and not r['front', 'engine L']['ok'], r
print('ORTHO TEST PASS')
