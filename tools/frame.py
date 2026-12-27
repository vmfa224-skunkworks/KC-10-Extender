# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Shared by render_r.py and ortho_check.py: the KC-10A's frame (from ../layout.py when it exists) and posing by DCS value.
layout.py names read here, each optional (else the placeholder below, printed as such). "aft" = meters aft of the nose tip:
  NOSE_X  LENGTH  HALF_SPAN  FDL_Z (model Z of the fuselage reference line)  GROUND_Z_MAIN (model Z)  FUSE_TOP (crown over FDL_Z)  FIN_TOP (fin tip over FDL_Z)
  ENGINE = dict(y=, lip_x=aft, axis_z=[, length=, diameter=])   the LEFT wing nacelle (the right one is mirrored); axis_z = model Z, as built
  TAIL_ENGINE = dict(lip_x=aft, axis_z=[, y=0, length=, diameter=])   the engine in the fin base (intake lip to exhaust), on the centerline
  CDS = dict(exit=(x, y, z)[, basket=(x, y, z)])   centerline drogue station: where the hose leaves the belly, model coords
  BASKET = (x, y, z) or HOSE = dict(basket=(x, y, z))   the basket in trail on the centerline, model coords (else CDS['basket'])
  GEAR = dict(nose_x=aft, main_x=aft, main_y=[, center_x=aft])   BOOM = dict(pivot=(x, y, z))   stowed flying boom (static)
  WING_PLANFORM = [dict(y=, x_le=aft, x_te=aft), ...]   only sorts top-view outline into leading / trailing edge
  flex_z(y)   the flight bend of the wing: ortho_check takes it out again before comparing with the (ground shape) drawings
  COLLISION_SHELLS
  VIEW = dict(boom=, basket=, hose_exit=, wingtip=, engine=, tail_engine=, nose_gear=, main_gear=, center_gear=, wing_root=, nose=, tail=)
         (x, y, z) model coords, LEFT side: overrides any aim point
VIEW only aims the cameras: approximate is fine. Keep it fixed once pictures are compared between rounds."""
import os, sys, importlib.util
from types import SimpleNamespace
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(path=None):
    path = path or os.path.join(ROOT, 'layout.py'); L = None
    if os.path.exists(path):
        s = importlib.util.spec_from_file_location('_layout', path); L = importlib.util.module_from_spec(s); s.loader.exec_module(L)
    f = SimpleNamespace(NOSE_X=27.7, HALF_SPAN=25.2, LENGTH=55.35, FDL_Z=0.0, GROUND_Z_MAIN=-4.6, FUSE_TOP=3.0, FIN_TOP=13.1, flex_z=None); got = []
    for k in vars(f):
        if hasattr(L, k): v = getattr(L, k); setattr(f, k, v if callable(v) else float(v)); got.append(k)
    x = lambda aft: f.NOSE_X-aft; z = f.FDL_Z; g = f.GROUND_Z_MAIN               # everything below: rough placeholders (a DC-10 / KC-10: 55.35 m, span 50.41 m, 17.7 m high)
    f.ENGINE = dict(y=8.0, lip_x=20.5, axis_z=z-2.4, length=6.2, diameter=2.9)
    f.TAIL_ENGINE = dict(y=0.0, lip_x=41.5, axis_z=z+4.6, length=11.0, diameter=3.2)
    f.CDS = dict(exit=(x(44.0), -.6, z-2.5))                      # hose exit on the aft belly a little right of center
    f.VIEW = dict(boom=(x(47.5), 0, z-1.9), wingtip=(x(33.0), f.HALF_SPAN, z+1.5), nose_gear=(x(6.5), 0, g+.8), main_gear=(x(27.0), 4.4, g+.9),
                  center_gear=(x(29.5), 0, g+.9), wing_root=(x(20), 3.0, z-1.8), nose=(x(2.5), 0, z-.2), tail=(x(52), 0, z+6.0))
    f.WING_PLANFORM = [dict(y=3.0, x_le=19.0, x_te=34.0), dict(y=f.HALF_SPAN, x_le=33.0, x_te=36.5)]
    for k in ('ENGINE', 'TAIL_ENGINE'):
        try:
            d = getattr(L, k); d = {a: b for a, b in d.items() if a in ('y', 'lip_x', 'axis_z', 'length', 'diameter')}
            getattr(f, k).update(d); got.append(k)
        except (AttributeError, KeyError, TypeError, ValueError): pass
    try: f.CDS = dict(exit=tuple(float(a) for a in L.CDS['exit'])); got.append('CDS')
    except (AttributeError, KeyError, TypeError, ValueError): pass
    f.BASKET = (f.CDS['exit'][0]-22.0, f.CDS['exit'][1], f.CDS['exit'][2]-6.0)
    for k, n in (('ENGINE', 'engine'), ('TAIL_ENGINE', 'tail_engine')): e = getattr(f, k); f.VIEW[n] = (x(e['lip_x']+e['length']/2), e['y'], e['axis_z'])
    f.VIEW['hose_exit'] = f.CDS['exit']
    try:
        e = L.GEAR; f.VIEW.update(nose_gear=(x(e['nose_x']), 0, g+.8), main_gear=(x(e['main_x']), e['main_y'], g+.9)); got.append('GEAR')
        if 'center_x' in e: f.VIEW['center_gear'] = (x(e['center_x']), 0, g+.9)
    except (AttributeError, KeyError, TypeError): pass
    try: f.VIEW['boom'] = tuple(L.BOOM['pivot']); got.append('BOOM')
    except (AttributeError, KeyError, TypeError): pass
    for src in (lambda: L.BASKET, lambda: L.HOSE['basket'], lambda: L.CDS['basket']):
        try: f.BASKET = tuple(float(a) for a in src()); got.append('BASKET'); break
        except (AttributeError, KeyError, TypeError, ValueError): pass
    f.VIEW['basket'] = f.BASKET
    if hasattr(L, 'WING_PLANFORM'): f.WING_PLANFORM = [{k: float(p[k]) for k in ('y', 'x_le', 'x_te')} for p in L.WING_PLANFORM]; got.append('WING_PLANFORM')
    v = getattr(L, 'VIEW', {}); f.VIEW.update(v); got += ['VIEW.'+k for k in v]; CELLS.update(getattr(L, 'COLLISION_SHELLS', ()))
    print('FRAME', path if L else 'no layout.py', '| from layout:', ', '.join(got) or 'nothing', '| the rest = placeholders in tools/frame.py', flush=True)
    return f


CELLS = {'FUSELAGE_TOP', 'CREW_1', 'ENGINE', 'WING_L', 'WING_R', 'FRONT_GEAR_BOX', 'LEFT_GEAR_BOX', 'RIGHT_GEAR_BOX', 'HOOK', 'WHEEL_F', 'WHEEL_L', 'WHEEL_R', 'LAUNCH_BAR'}
UP = {0: 0.0, 3: 0.0, 5: 0.0}; DOWN = {0: 1.0, 3: 1.0, 5: 1.0}


def parse_args(A):
    """every --args "0=1,3=1" on the command line -> dict"""
    e = {}
    for i, a in enumerate(A):
        if a == '--args': e.update({int(k): float(v) for k, v in (p.split('=') for p in A[i+1].split(',') if p)})
    return e


def _fcurves(ad):
    if hasattr(ad.action, 'fcurves'): return list(ad.action.fcurves)
    from bpy_extras import anim_utils
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot); return list(cb.fcurves) if cb else []


def drawing_python(given=None):
    """a Python with numpy and Pillow for the drawing part: the one named with --python, else Blender's own, python3 or python"""
    import subprocess, sys
    env = {k: v for k, v in os.environ.items() if not k.startswith('PYTHON')}
    for p in [given] if given else [sys.executable, 'python3', 'python']:
        if not p or os.path.basename(p).lower().startswith('blender'): continue
        try:
            if subprocess.run([p, '-I', '-c', 'import numpy, PIL'], env=env, capture_output=True).returncode == 0: return p
        except OSError: pass
    raise SystemExit('no Python with numpy and Pillow found: name one with --python PROGRAM')


class Poser:
    """Hides collision cells and everything but `only` / `hide` prefixes; pose({value: x}) as DCS would
    (action '<number>_name', frame 100 + 100 * x)."""
    def __init__(s, only='', hide=''):
        import bpy
        s.bpy = bpy; only = tuple(filter(None, only.split(','))); hide = tuple(filter(None, hide.split(','))); s.act = {}; s.obj = list(bpy.data.objects); s.wires = []
        for o in s.obj:
            ad = o.animation_data
            if ad and ad.action:
                n = ad.action.name.split('_')[0]
                if n.isdigit(): s.act[o.name] = (int(n), [(f.data_path, f.array_index, f) for f in _fcurves(ad)]); ad.action = None
        s.base = {o.name: o.type == 'MESH' and (o.name.split('.')[0] in CELLS or o.name.endswith('_collision') or not o.data.polygons
                  or bool(only) and not o.name.startswith(only) or bool(hide) and o.name.startswith(hide)) for o in s.obj}
        s.shown = [o for o in s.obj if o.type == 'MESH' and not s.base[o.name]]
        if not s.shown: raise SystemExit(f'nothing to show (only={only} hide={hide}); meshes: {sorted(o.name for o in s.obj if o.type == "MESH")[:40]}')

    def pose(s, args):
        for o in s.obj: o.hide_render = s.base[o.name]
        off = []
        for name, (arg, fcs) in s.act.items():
            o = s.bpy.data.objects[name]; f = 100+100*args.get(arg, 0.0)
            for p, i, fc in fcs:
                v = fc.evaluate(f)
                if p == 'VISIBLE':
                    if v < .5: off.append(o)
                    continue
                q = getattr(o, p)
                if hasattr(q, '__setitem__'): q[i] = v
                else: setattr(o, p, v)
        for o in off:
            for c in [o]+list(o.children_recursive): c.hide_render = True
        for w, o in s.wires: w.hide_render = o.hide_render
        s.bpy.context.view_layer.update()
