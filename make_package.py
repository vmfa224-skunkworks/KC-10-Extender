#!/usr/bin/env python3
# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Packs a finished build (build.py --export) as an Open Mod Manager package.

  python3 make_package.py --build DIR --texconv TEXCONV [--version NAME] [--dds FOLDER]

Converts the pictures in DIR to .dds (BC7), then writes DIR/V224_KC-10A_Extender_NAME.ozp from them, the .edm files in DIR and
the text files in mod/. LICENSE and NOTICE.md go into the aircraft folder. --dds = a folder with finished .dds files; then no texconv is needed."""
import argparse
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent; TOP = 'V224_KC10'; MOD = f'{TOP}/Mods/aircraft/V224_KC10'
PICTURES = ['kc10a_travis', 'kc10a_travis_wing', 'kc10a_travis_eng', 'kc10a_nm', 'kc10a_wing_nm', 'kc10a_eng_nm', 'kc10a_roughmet', 'kc10a_wing_roughmet', 'kc10a_eng_roughmet',
            'kc10_drogue', 'kc10_lights', 'kc10a_boom', 'kc10a_boom_nm', 'kc10a_boom_roughmet', 'v224_fakelight']
SHAPES = [f'{s}{n}' for s in ('v224_kc10a', 'v224_kc10a_boom') for n in ('', '_lod1', '_lod2', '_lod3')]
ap = argparse.ArgumentParser(); ap.add_argument('--build', required=True); ap.add_argument('--texconv'); ap.add_argument('--dds'); ap.add_argument('--version', default='own'); a = ap.parse_args()
D = Path(a.build).resolve(); T = Path(a.dds).resolve() if a.dds else D/'dds'
missing = [f'{n}.edm' for n in SHAPES if not (D/f'{n}.edm').exists()]
if missing: sys.exit(f'not in {D}: {", ".join(missing)}. Run build.py with --export first')
if not a.dds:
    if not a.texconv: sys.exit('give --texconv PROGRAM or --dds FOLDER')
    T.mkdir(parents=True, exist_ok=True)
    for n in PICTURES: subprocess.run([a.texconv, '-nologo', '-f', 'BC7_UNORM', '-m', '0', '-y', '--ignore-srgb', '-o', str(T), str(D/f'{n}.png')], check=True)
missing = [f'{n}.dds' for n in PICTURES if not (T/f'{n}.dds').exists()]
if missing: sys.exit(f'not in {T}: {", ".join(missing)}')
out = D/f'V224_KC-10A_Extender_{a.version}.ozp'
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
    z.writestr('modpack.xml', f'<Open_Mod_Manager_Package>\n\t<install>{TOP}</install>\n\t<category>Generic</category>\n\t<description>KC-10A Extender, AI tanker, own build "{a.version}".</description>\n</Open_Mod_Manager_Package>\n')
    for p in sorted((ROOT/'mod'/'V224_KC10').rglob('*')):
        if p.is_file(): z.write(p, f'{MOD}/{p.relative_to(ROOT/"mod"/"V224_KC10").as_posix()}')
    z.write(ROOT/'LICENSE', f'{MOD}/LICENSE.txt'); z.write(ROOT/'NOTICE.md', f'{MOD}/NOTICE.md')
    for n in SHAPES: z.write(D/f'{n}.edm', f'{MOD}/Shapes/{n}.edm')
    for n in PICTURES: z.write(T/f'{n}.dds', f'{MOD}/Textures/{n}.dds', zipfile.ZIP_STORED)
print('wrote', out)
