#!/usr/bin/env python3
# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Runs the whole build chain, one Blender run per stage.

  python3 build.py --blender BLENDER --out DIR [--scale 0.25] [--fin-picture LEFT.png] [--export] [--from STAGE] [--to STAGE] [--list]

BLENDER = the Blender program (4.5 or 5.x). DIR = an empty folder. --scale = size of the pictures, 1 = 4096 x 4096 as in the release.
--fin-picture = an extra picture for the fin (optional). --export = also write the .edm files; it needs Eagle Dynamics' add-on io_scene_edm,
enabled in that Blender. Without it the light sprites are left out and the last stage only checks each file.
--from / --to = run only a part of the chain (names: --list). Python needs numpy and Pillow. A failed stage stops the build."""
import argparse
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ap = argparse.ArgumentParser(description='Builds the KC-10A Extender model.')
ap.add_argument('--blender', default='blender'); ap.add_argument('--out', default='out'); ap.add_argument('--scale', default='1')
ap.add_argument('--fin-picture'); ap.add_argument('--export', action='store_true'); ap.add_argument('--from', dest='first'); ap.add_argument('--to', dest='last')
ap.add_argument('--list', action='store_true'); ap.add_argument('--threads', default='0', help='Blender threads, 0 = all'); a = ap.parse_args()
D = Path(a.out).resolve(); S = ROOT/'stages'
chain = []


def blender(name, blend, script, *args):
    chain.append((name, [a.blender, '-b', '-t', a.threads, *([str(D/blend)] if blend else []), '--python-exit-code', '1', '-P', str(script), '--', *map(str, args)]))


def python(name, script, *args): chain.append((name, [sys.executable, '-B', str(S/script), *map(str, args)]))


# the hose type
blender('build', None, ROOT/'build_kc10.py', '--out', D)
blender('uv', 'kc10a.blend', S/'uv_kc10.py', '--out', D)
blender('paint', 'kc10_painted.blend', S/'paint_kc10.py', '--out', D, '--scale', a.scale, *(['--fin-picture', Path(a.fin_picture).resolve()] if a.fin_picture else []))
blender('detail', 'kc10_painted.blend', S/'detail_kc10.py', '--out', D, '--scale', a.scale)
python('drogue-texture', 'paint_drogue_texture.py', D/'kc10_drogue.png')
blender('hose', 'kc10_painted.blend', S/'add_hose.py', '--out', D/'kc10a_hose.blend', '--drogue-png', D/'kc10_drogue.png')
blender('lights', 'kc10a_hose.blend', S/'lights_kc10.py', '--out', D/'kc10a_final.blend')
if a.export:
    python('sprite-texture', 'fakelight_texture.py', D/'v224_fakelight.png')
    blender('sprites', 'kc10a_final.blend', S/'add_fake_lights.py', '--lights', D/'kc10a_final_lights.json', '--tex', D/'v224_fakelight.png', '--save', D/'kc10a_final.blend')
blender('motion', 'kc10a_final.blend', S/'add_motion.py', '--spec', S/'motion_kc10.py', '--out', D/'kc10a_final.blend')
blender('check-assembly', 'kc10a_final.blend', S/'check_assembly.py')
blender('check-hose', 'kc10a_final.blend', S/'check_hose.py', '--jobs', 1)
# the boom type, made from the finished hose type
python('boom-texture', 'paint_boom_texture.py', '--out', D)
blender('boom', 'kc10a_final.blend', S/'add_boom.py', '--out', D/'kc10a_boom.blend', '--tex', D)
blender('check-boom-assembly', 'kc10a_boom.blend', S/'check_assembly.py')
blender('check-boom', 'kc10a_boom.blend', S/'check_boom.py')
# levels of detail and export, both types
ed = ['--require-ed'] if a.export else []
for kind, blend, stem, shape in (('hose', 'kc10a_final.blend', 'kc10_lod', 'v224_kc10a'), ('boom', 'kc10a_boom.blend', 'kc10_boom_lod', 'v224_kc10a_boom')):
    blender(f'finish-{kind}', blend, S/'finish_kc10.py', '--out', D, '--name', shape, *ed)
    for n in (1, 2, 3):
        blender(f'lod-{kind}-{n}', blend, S/'lod_kc10.py', '--level', n, '--out', D/f'{stem}{n}.blend')
        blender(f'finish-{kind}-{n}', f'{stem}{n}.blend', S/'finish_kc10.py', '--out', D, '--name', f'{shape}_lod{n}', *ed)

names = [n for n, _ in chain]
if a.list: print('\n'.join(names)); sys.exit()
for n in (a.first, a.last):
    if n and n not in names: sys.exit(f'no stage called {n}; see --list')
todo = chain[names.index(a.first) if a.first else 0:names.index(a.last)+1 if a.last else None]
D.mkdir(parents=True, exist_ok=True)
for name, cmd in todo:
    t = time.time(); log = D/f'{name}.log'
    with open(log, 'w') as f: code = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT).returncode
    print(f'{"ok" if code == 0 else "FAILED"}  {name}  {time.time()-t:.0f} s', flush=True)
    if code: sys.exit(''.join(open(log).readlines()[-15:])+f'\nstage {name} failed, see {log}')
print('done:', D)
