# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Acceptance check: true orthographic outlines of the KC-10A model against the reference drawings (ref/ortho_*.png).
blender -b FILE.blend -P tools/ortho_check.py -- --out DIR [--only kc10_wing] [--views side,top,front] [--args "0=1,3=1,5=1"]
   [--no-flex] [--with-hose] [--ref ref/ORTHO.md] [--limit 0.15] [--gate 1.5] [--layout FILE] [--python PROGRAM] [--strict]
FLIGHT SHAPE: the drawings show the wing on the ground; when layout.py has flex_z(y) it is taken out of every kc10_wing_* vertex
and of every kc10_engine* vertex (one shift per nacelle: flex_z at layout ENGINE y, so a nacelle stays rigid; pylons belong in
kc10_engines_*). The tail engine (kc10_tail_*) is on the body and is never shifted. The hose family is hidden unless --with-hose (a hose in trail is not in the drawings)
before comparing. --no-flex compares as built.
Regions are boxes around layout.py's numbers (regions() below). Where the drawing itself is wrong, list it in the ORTHO.md json
block as "notes": {"side/main gear": "art 0.5 m too far forward"}: printed as 'note' and never counted.
Scale, origin and file names come from the ```json block of ref/ORTHO.md. Gear DOWN by default, as drawn.
Writes DIR/overlay_<view>.png (blue = drawing with its inner lines, orange = model outline, red rings = worst spots) and prints
one table: per region the worst place where the model is OUTSIDE the drawing (+) and INSIDE it (-), meters, with position
(x_aft of the nose, y left, z over the fuselage datum line), the median and 95 % distance, and how much of the drawn outline
has any model outline within --gate. --only FAMILY: only that family's regions are judged; elsewhere just 'sticks out of the
drawing' is reported. A region row is OK when both worst values are within --limit; --strict exits 1 if any judged row is not.
The comparison itself runs in a Python with numpy and Pillow (--python, else Blender's own, python3 or python): python3 -I ortho_check.py --compare DIR/ortho_job.json"""
import sys, os, json, re



def regions(G):
    """view -> [(name, family that owns the drawn outline there, test on (x_aft, z) / (x_aft, y left) / (y left, z)), ...]; first
    match wins. z is over the fuselage reference line. Boxes only sort outline points, they are not dimensions. The tail engine has a side and a front region only (in the top view it lies inside the fuselage outline).
    G = geo() of the frame: length, half_span, fin_top, ground, crown, belly, eng = {engine, tail_engine}, gear = (nose_x, main_x, center_x), wing = [(y, x_le, x_te)]."""
    Ln, S, top_z, crown, belly = G['length'], G['half_span'], G['fin_top'], G['crown'], G['belly']; Wg = sorted(G['wing']); nx, mx, cx = G['gear']
    E = [(G['eng']['engine'], 'engine', 'engine'), (G['eng']['tail_engine'], 'tail engine', 'tail')]

    def mid(y):                                             # chord middle of the wing at span |y|
        y = min(max(abs(y), Wg[0][0]), Wg[-1][0])
        for (a, la, ta), (b, lb, tb) in zip(Wg, Wg[1:]):
            if y <= b: u = (y-a)/max(b-a, 1e-9); return (la+ta)/2*(1-u)+(lb+tb)/2*u
        return (Wg[-1][1]+Wg[-1][2])/2
    wing_z = lambda y: -1.6+.09*(abs(y)-2.5)                # about where the wing is in the front view (5 deg dihedral)

    def inx(e, x): return e['lip_x']-.6 < x < e['lip_x']+e['length']+1.5
    def side_ok(e, o, x, z):                                # in side view the engines may overlap: a point goes to the nearer axis
        return (inx(e, x) and abs(z-e['z']) < e['diameter']/2+.3 and not (inx(o, x) and abs(z-o['z']) < o['diameter']/2+.3 and abs(z-o['z']) < abs(z-e['z'])))
    side = [('fin tip', 'tail', lambda x, z: x > Ln-10 and z > top_z-2.0)]
    for (e, n, ow), (o, _, _) in ((E[0], E[1]), (E[1], E[0])): side.append((f'{n}', ow, lambda x, z, e=e, o=o: side_ok(e, o, x, z)))
    side += [('fin', 'tail', lambda x, z: x > Ln-13 and z > crown+.4),
             ('nose gear', 'gear', lambda x, z: abs(x-nx) < 2.5 and z < belly-.2), ('main gear', 'gear', lambda x, z: min(abs(x-mx), abs(x-cx)) < 4 and z < belly-.2)]
    side += [('nose', 'fuselage', lambda x, z: x < 7), ('crown', 'fuselage', lambda x, z: x < Ln-13 and z > 0), ('belly', 'fuselage', lambda x, z: x < Ln-14 and z <= 0),
             ('tail cone', 'tail', lambda x, z: True)]
    top = [('nose', 'fuselage', lambda x, y: x < 7)]
    front = [('fin tip', 'tail', lambda y, z: z > top_z-2.0)]
    for e, n, ow in E:
        for sign, sd in ((1, 'L'), (-1, 'R')):
            if ow == 'tail' and sign < 0: continue                  # the tail engine is on the centerline: one region
            if ow != 'tail': top.append((f'{n} {sd if ow != "tail" else ""}'.strip(), ow, lambda x, y, e=e, c=sign*e['y']: abs(y-c) < e['diameter']/2+.3 and e['lip_x']-.6 < x < e['lip_x']+e['length']))
            front.append((f'{n} {sd if ow != "tail" else ""}'.strip(), ow, lambda y, z, e=e, c=sign*e['y']: abs(y-c) < e['diameter']/2+.2 and abs(z-e['z']) < e['diameter']/2+.2))
    front.append(('fin', 'tail', lambda y, z: z > crown+.2 and abs(y) < 1.6))
    top += [('stabilizer tip', 'tail', lambda x, y: x > Ln-9 and abs(y) > 5.5), ('stabilizer', 'tail', lambda x, y: x > Ln-11 and abs(y) > 1.4),
            ('wingtip', 'wing', lambda x, y: abs(y) > S-1.5), ('wing root fillet', '', lambda x, y: 2.2 < abs(y) < 3.6 and x < mid(y)-2),
            ('wing leading edge', 'wing', lambda x, y: abs(y) > 2.9 and x < mid(y)), ('wing trailing edge', 'wing', lambda x, y: abs(y) > 2.6 and x < Ln-11),
            ('fuselage side', 'fuselage', lambda x, y: x < Ln-11), ('tail cone', 'tail', lambda x, y: True)]
    front += [('gear', 'gear', lambda y, z: abs(y) < 5 and z < belly-.2), ('stabilizer', 'tail', lambda y, z: 1.9 < abs(y) < 8.5 and z > wing_z(y)+.8),
              ('wingtip', 'wing', lambda y, z: abs(y) > S-1.5), ('wing', 'wing', lambda y, z: abs(y) > 2.8), ('fuselage', 'fuselage', lambda y, z: True)]
    return dict(side=side, top=top, front=front)


def geo(L):
    """the frame's numbers that regions() needs, in drawing coordinates"""
    eng = {k: dict(y=e['y'], lip_x=e['lip_x'], z=e['axis_z']-L.FDL_Z, length=e['length'], diameter=e['diameter']) for k, e in (('engine', L.ENGINE), ('tail_engine', L.TAIL_ENGINE))}
    g = L.GROUND_Z_MAIN-L.FDL_Z; gear = tuple(L.NOSE_X-L.VIEW[k][0] for k in ('nose_gear', 'main_gear', 'center_gear'))
    return dict(length=L.LENGTH, half_span=L.HALF_SPAN, ground=g, fin_top=L.FIN_TOP, crown=L.FUSE_TOP, belly=L.FUSE_TOP-6.0, eng=eng, gear=gear,
                wing=[(p['y'], p['x_le'], p['x_te']) for p in L.WING_PLANFORM])


SHOW = dict(side=lambda h, v: f'x {h:6.2f}  z {v:+6.2f}', top=lambda h, v: f'x {h:6.2f}  y {v:+6.2f}', front=lambda h, v: f'y {h:+6.2f}  z {v:+6.2f}')
FAMILIES = ('fuselage', 'wing', 'tail', 'engine', 'gear')


def compare(job):
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont
    J = json.load(open(job)); lim, gate = J['limit'], J['gate']; only = J['only']; whole = not only
    fam = {f for f in FAMILIES for o in only if o.split('_')[1:2] and o.split('_')[1].rstrip('s') == f.rstrip('s')} if only else set(FAMILIES)
    if only and not fam: print(f'NOTE: no region belongs to {only}; only what sticks out of the drawing is reported')
    font = ImageFont.load_default(size=22); bad = 0; rows = []
    REGIONS = regions(J['geo']); NOTE = {tuple(k.split('/', 1)): v for k, v in J['notes'].items()}
    print(f'\n{"view":6}{"region":20}{"worst +":>8} {"at":25}{"worst -":>8} {"at":25}{"median":>7}{"95 %":>7}{"found":>7}  verdict (limit {lim} m)')

    def edge(M):                                            # outline pixels of a mask (4-neighborhood), and their positions
        P = np.pad(M, 1); E = M & ~(P[:-2, 1:-1] & P[2:, 1:-1] & P[1:-1, :-2] & P[1:-1, 2:]); y, x = np.nonzero(E); return np.stack([x, y], 1).astype(np.float32)

    def nearest(A, B):
        D = np.empty(len(A), np.float32); I = np.empty(len(A), int); q = (B*B).sum(1)
        for i in range(0, len(A), 1500):
            a = A[i:i+1500]; d = (a*a).sum(1)[:, None]+q[None]-2*a@B.T; k = d.argmin(1); I[i:i+1500] = k; D[i:i+1500] = np.sqrt(((a-B[k])**2).sum(1))
        return D, I
    for v in J['views']:
        ppm, ox, oy = v['ppm'], *v['origin']; name = v['name']; top = name == 'top'
        W = lambda P: ((P[:, 0]-ox)/ppm, (oy-P[:, 1])/ppm*(-1 if top else 1))
        S = np.asarray(Image.open(v['sil']).convert('L')) < 128; ink = np.asarray(Image.open(v['file']).convert('L')); M = np.asarray(Image.open(v['render']).convert('RGBA'))[:, :, 3] > 127
        if S.shape != M.shape: raise SystemExit(f'{name}: drawing {S.shape} and render {M.shape} differ')
        if S.mean() > .9 or S.mean() < .005: raise SystemExit(f'{name}: {v["sil"]} is not a black-on-white silhouette')
        if not M.any(): raise SystemExit(f'{name}: the model is not in the picture (wrong NOSE_X / FDL_Z / objects?)')
        if M[0].any() or M[-1].any() or M[:, 0].any() or M[:, -1].any(): print(f'NOTE {name}: the model runs out of the drawing frame')
        A, B = edge(S), edge(M); da, _ = nearest(A, B); db, _ = nearest(B, A); at = lambda K, P: K[P[:, 1].astype(int), P[:, 0].astype(int)]
        sa = np.where(at(M, A), 1, -1)*da/ppm               # drawn outline: covered by the model (+ too big) or not (- too small)
        sb = np.where(at(S, B), -1, 1)*db/ppm               # model outline: outside the drawing (+) or inside (-)
        rings = []

        def region(P):
            h, k = W(P); out = np.full(len(P), -1)
            for i, (_, _, t) in reversed(list(enumerate(REGIONS[name]))): out[[bool(t(a, b)) for a, b in zip(h.tolist(), k.tolist())]] = i
            return out
        ra, rb = region(A), region(B)
        if J['symmetric'] is False and name != 'side':      # one side modeled: judge the side that has it, drop the other half of the drawing
            half = (W(B)[1] if top else W(B)[0]); s = 1 if half.mean() > 0 else -1; ra[(W(A)[1] if top else W(A)[0])*s < -.05] = -1
        for i, (rn, owner, _) in enumerate(REGIONS[name]):
            if owner is None: continue
            note = NOTE.get((name, rn)); judged = owner in fam or whole; a, b = ra == i, rb == i
            if not a.any() and not b.any(): continue
            near = np.abs(sa) <= gate; use = a & near if judged else a & False; P = [A[use]]; D = [sa[use]]
            ub = b & ((sb > 0) if not whole else True); P.append(B[ub]); D.append(sb[ub]); P, D = np.concatenate(P), np.concatenate(D)
            if not len(D):
                if judged and a.any() and not note: rows.append(dict(view=name, region=rn, found=0.0, ok=False)); bad += 1; print(f'{name:6}{rn:20}{"no model outline within the gate":>40}  MISSING')
                continue
            if not judged and D.max() <= lim: continue
            h, k = W(P); hi, lo = int(D.argmax()), int(D.argmin()); c = np.abs(D); found = float(near[a].mean()) if a.any() else 1.0
            good = D[hi] <= lim and D[lo] >= -lim and found > .9; state = ('ok' if good else 'CHECK') if judged else 'sticks out'
            if judged and found <= .9: state = 'MISSING PART' if found < .5 else 'CHECK (gaps)'
            if whole and not owner: state = 'shared'
            if note and judged: state = 'note: '+note
            bad += judged and bool(owner) and not good and not note; pos = lambda j: SHOW[name](h[j], k[j])
            print(f'{name:6}{rn:20}{max(D[hi], 0):+8.2f} {pos(hi) if D[hi] > 0 else "":25}{min(D[lo], 0):+8.2f} {pos(lo) if D[lo] < 0 else "":25}{np.median(c):7.2f}{np.percentile(c, 95):7.2f}{found if judged else 1:7.0%}  {state}')
            rows.append(dict(view=name, region=rn, plus=float(max(D[hi], 0)), minus=float(min(D[lo], 0)), median=float(np.median(c)), p95=float(np.percentile(c, 95)), found=found, ok=bool(good), judged=bool(judged and owner and not note)))
            rings += [(P[j], D[j]) for j in {hi, lo} if abs(D[j]) > lim]
        I = np.empty((*S.shape, 3), np.uint8); I[:] = (18, 20, 24); I[S] = (30, 40, 54); I[M] = I[M]//2+np.array((38, 28, 14), np.uint8); I[ink < 185] = (88, 160, 235)
        for P, c in ((A, (88, 160, 235)), (B, (255, 150, 40))):
            for dx, dy in ((0, 0), (1, 0), (0, 1)): I[np.minimum(P[:, 1].astype(int)+dy, S.shape[0]-1), np.minimum(P[:, 0].astype(int)+dx, S.shape[1]-1)] = c
        im = Image.fromarray(I); d = ImageDraw.Draw(im); d.text((14, 10), f'{name}   blue = reference drawing, orange = model   {" ".join(only) or "whole aircraft"}', font=font, fill=(225, 228, 232))
        for (x, y), e in rings: d.ellipse((x-16, y-16, x+16, y+16), outline=(255, 70, 70), width=3); d.text((x+20, y-12), f'{e:+.2f}', font=font, fill=(255, 110, 110))
        d.line((14, 60, 14+5*ppm, 60), fill=(225, 228, 232), width=3); d.text((20+5*ppm, 46), '5 m', font=font, fill=(225, 228, 232)); im.save(v['overlay']); print(f'       -> {v["overlay"]}')
    json.dump(rows, open(os.path.join(os.path.dirname(job), 'ortho_result.json'), 'w'), indent=1); print(f'ORTHO {bad} of {sum(r.get("judged", True) for r in rows)} judged regions not ok'); return bad


def render():
    import bpy, subprocess
    from mathutils import Matrix, Vector
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import frame
    A = sys.argv[sys.argv.index('--')+1:]; opt = lambda k, d=None: A[A.index(k)+1] if k in A else d
    out = os.path.abspath(opt('--out')); os.makedirs(out, exist_ok=True); ref = os.path.abspath(opt('--ref', os.path.join(frame.ROOT, 'ref', 'ORTHO.md'))); L = frame.load(opt('--layout')); python = frame.drawing_python(opt('--python'))
    m = re.search(r'```json\s*(\{.*?\})\s*```', open(ref).read(), re.S)
    if not m: raise SystemExit(f'{ref}: no ```json block with px_per_m / side / top / front')
    J = json.loads(m.group(1)); P = frame.Poser(opt('--only', ''), ','.join(filter(None, [opt('--hide', ''), '' if '--with-hose' in A else 'kc10_hose']))); P.pose({**frame.DOWN, **frame.parse_args(A)})
    vis = [o for o in P.shown if not o.hide_render]; ys = [(o.matrix_world @ Vector(c)).y for o in vis for c in o.bound_box]
    if L.flex_z and '--no-flex' not in A:
        n = 0; ENG = [L.ENGINE['y']]
        for o in vis:
            wing, eng = o.name.startswith('kc10_wing_'), o.name.startswith('kc10_engine')
            if not (wing or eng): continue
            M = o.matrix_world.copy(); me = o.data = o.data.copy(); W = [M @ v.co for v in me.vertices]; I = M.inverted(); n += 1
            for v, p in zip(me.vertices, W): y = min(ENG, key=lambda s: abs(s-abs(p.y))) if eng else p.y; v.co = I @ Vector((p.x, p.y, p.z-L.flex_z(y)))
            me.update()
        print(f'FLEX taken out of {n} wing / engine objects (tip {L.flex_z(L.HALF_SPAN):.2f} m); --no-flex compares the flight shape as built')
    elif not L.flex_z: print('FLEX: no flex_z in layout.py, compared as built')
    sc = bpy.context.scene; r = sc.render; r.engine = 'BLENDER_WORKBENCH'; r.film_transparent = True; r.resolution_percentage = 100; r.pixel_aspect_x = r.pixel_aspect_y = 1
    r.image_settings.file_format = 'PNG'; r.image_settings.color_mode = 'RGBA'; r.use_border = False; sc.display.shading.show_backface_culling = False; sc.display.shading.show_xray = False; sc.display.render_aa = '8'
    for o in bpy.data.objects:
        if o.type not in ('MESH', 'CAMERA', 'LIGHT', 'EMPTY'): o.hide_render = True
    cam = bpy.data.objects.new('_ortho', bpy.data.cameras.new('_ortho')); sc.collection.objects.link(cam); sc.camera = cam; c = cam.data; c.type = 'ORTHO'; c.sensor_fit = 'HORIZONTAL'; c.clip_start = 1; c.clip_end = 1000
    # image right, image up, toward the camera; world position of drawing coordinates (h, v)
    AX = dict(side=((-1, 0, 0), (0, 0, 1), (0, 1, 0)), top=((-1, 0, 0), (0, -1, 0), (0, 0, 1)), front=((0, 1, 0), (0, 0, 1), (1, 0, 0)))
    WANT = dict(side=('x_aft', 'z'), top=('x_aft', '-y_left'), front=('y_left', 'z')); o0 = Vector((L.NOSE_X, 0, L.FDL_Z)); V = []
    for n in opt('--views', 'side,top,front').split(','):
        s = J[n]; ppm = float(s.get('px_per_m', J['px_per_m'])); ox, oy = s['origin_px']; d = os.path.dirname(ref)
        if (s['x_axis'], s['y_axis']) != WANT[n]: raise SystemExit(f'{ref}: {n} axes {s["x_axis"]}, {s["y_axis"]}: this tool needs {WANT[n]}')
        f, sil = (os.path.join(d, s[k]) for k in ('file', 'sil')); b = open(sil, 'rb').read(24); w, h = int.from_bytes(b[16:20], 'big'), int.from_bytes(b[20:24], 'big')
        R, U, T = (Vector(a) for a in AX[n]); cam.matrix_world = Matrix.Translation(o0+R*((w/2-ox)/ppm)+U*((oy-h/2)/ppm)+T*300) @ Matrix((R, U, T)).transposed().to_4x4()
        c.ortho_scale = w/ppm; r.resolution_x, r.resolution_y = w, h; r.filepath = os.path.join(out, f'_model_{n}.png'); bpy.context.view_layer.update(); bpy.ops.render.render(write_still=True)
        V.append(dict(name=n, ppm=ppm, origin=[ox, oy], file=f, sil=sil, render=r.filepath, overlay=os.path.join(out, f'overlay_{n}.png')))
    job = os.path.join(out, 'ortho_job.json'); only = [o for o in opt('--only', '').split(',') if o]
    json.dump(dict(views=V, limit=float(opt('--limit', .15)), gate=float(opt('--gate', 1.5)), only=only, symmetric=min(ys) < -.3*max(max(ys), .1) and max(ys) > -.3*min(ys), geo=geo(L), notes=J.get('notes', {})), open(job, 'w'))
    env = {k: v for k, v in os.environ.items() if not k.startswith('PYTHON')}; sys.stdout.flush()
    e = subprocess.run([python, '-I', os.path.abspath(__file__), '--compare', job], env=env).returncode
    for v in V: os.path.exists(v['render']) and os.remove(v['render'])
    if e > 1 or (e and '--strict' in A): sys.exit(e)


if '--compare' in sys.argv: sys.exit(1 if compare(sys.argv[sys.argv.index('--compare')+1]) else 0)
elif __name__ == '__main__': render()
