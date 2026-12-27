# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""KC-10A, surface stage 1: UV layouts, layer `UVMap`, one 0..1 atlas per texture set (surf_kc10.SETS), one material per set.
blender -b DIR/kc10a.blend -P stages/uv_kc10.py -- --out DIR        -> DIR/kc10_painted.blend, DIR/uv_report.json
Marked seams + seams where the density class or the chart zone changes + seams by angle where an island stretches; density = class weight."""
import sys, os, json, math
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import bpy
from mathutils import Vector
import surf_kc10 as S
L = S.L
BAD = dict(aniso=1.30, area=1.45)                                  # 95th percentile stretch an island may have before it is cut again
SEE, LOW, HID = 1.5, .7, .35
SIDE, AFT, FIN, NOSE = 1.2, 1.4, 2.4, 1.7                                   # fuselage set: sides carry the lettering, aft and belly face the receiver, the nose section most of the lettering
# the body is cut into charts, else a 50 m strip would set the scale of the whole atlas: stations clear of every marking
BODY_X = (16.8, 27.9, 40.4); WING_Y = (13.0,)


def weights(parts, cls):
    """per face density class"""
    trees = {p.name: p.bvh() for p in parts}; box = {p.name: (p.V.min(0), p.V.max(0)) for p in parts}; out = {}; d = Vector((.31, .17, .935)).normalized()
    def inside(tree, q):
        o = Vector(q); n = 0
        for _ in range(60):
            h, nr, _, _ = tree.ray_cast(o, d)
            if h is None: break
            n += 1 if nr.dot(d) > 0 else -1; o = h+d*1e-5
        return n > 0
    for p in parts:
        n = p.name; w = np.ones(p.nf); nz = p.fn[:, 2]; z = p.fc[:, 2]; kind = cls[n]['kind']; hid = np.zeros(p.nf, bool)
        if n == 'kc10_fuselage_body': w[:] = SIDE; w[(p.xr > BODY_X[1]) & (z < .2)] = AFT; w[(nz < -.75)] = AFT; w[(nz > .8) & (p.xr > 5.6)] = LOW; w[(p.xr < 9.65) & (nz > -.75) & ((nz < .8) | (p.xr < 5.6))] = NOSE; w[(p.xr > 40.4) & (z < 0)] = SEE
        elif n in ('kc10_fuselage_boom', 'kc10_fuselage_boom_tail', 'kc10_fuselage_operator', 'kc10_fuselage_hose_collar', 'kc10_fuselage_exhaust_lip'): w[:] = SEE
        elif n == 'kc10_fuselage_hose_tunnel_dark': w[:] = 1.
        elif n in ('kc10_fuselage_antennas_dark', 'kc10_fuselage_fittings'): w[:] = SIDE
        elif n.startswith(('kc10_tail_fin', 'kc10_tail_rudder')): w[:] = FIN
        elif n.startswith('kc10_wing'): w[:] = np.where(nz > .15, LOW, SEE)
        elif 'stab' in n or 'elevator' in n: w[:] = np.where(nz > .15, LOW, SEE)
        elif n == 'kc10_tail_cowl': w[:] = np.where(p.xr > 45, SEE, SIDE)
        elif S.is_door(n) or S.is_wingdoor(n): w[:] = SEE
        elif '_cowl' in n or '_pylon' in n: w[:] = 1.2
        elif '_core' in n: w[:] = SEE
        elif '_fan_dark' in n or '_engine_dark' in n: w[:] = .5
        elif '_tire' in n: w[:] = .6
        elif n.startswith('kc10_gear'): w[:] = .75
        if '_dark' in n and n.startswith(('kc10_fuselage', 'kc10_wing')) and 'antennas' not in n and 'tunnel' not in n: w[:] = .9 if 'glass' in n else .6
        hid = kind == S.WELL
        if ('_cowl' in n or '_core' in n) and n[13].isdigit(): s_, u_, v_ = S.engine_st(n, p.fc); inn = p.fn[:, 1]*u_+p.fn[:, 2]*v_ < 0; hid |= inn & ((s_ > .35) if '_cowl' in n else (s_ > 0)); hid |= ('_core' in n) & (s_ < 3.0)
        if n in ('kc10_tail_cowl', 'kc10_tail_core'): hid |= np.isin(kind, (S.DARK, S.DUCT)) & (p.xr > 42.6)
        me = p.o.data; near = [q for q in parts if q is not p and (box[q.name][0] < box[n][1]).all() and (box[q.name][1] > box[n][0]).all()]
        for i, f in enumerate(me.polygons):
            if hid[i]: continue
            fc, fn = p.fc[i], p.fn[i]
            for q in near:                                          # wholly inside another solid
                lo, hi = box[q.name]
                if (fc < lo).any() or (fc > hi).any(): continue
                if inside(trees[q.name], fc+fn*.002) and all(inside(trees[q.name], p.V[v]*.98+fc*.02) for v in f.vertices): hid[i] = True; break
        w[hid] = np.minimum(w[hid], HID); out[n] = w
    return out


def zones(p, kind=None):
    """chart zones: a seam wherever the label changes"""
    n = p.name; x = p.xr; ay = np.abs(p.fc[:, 1])
    if n == 'kc10_fuselage_body':                                  # wells: walls and floor by the direction they face
        z = np.searchsorted(BODY_X, x); w = kind == S.WELL; a = np.argmax(np.abs(p.fn), 1); return np.where(w, 10+2*a+(p.fn[np.arange(p.nf), a] > 0), z)
    if n.startswith('kc10_wing_panel'): return np.searchsorted(WING_Y, ay)
    if '_tire' in n:                                               # each tire: two sides and the tread in two halves; the axle = the direction in which the wheel is thin
        sh = p.shells(); lab = np.zeros(p.nf, int)
        for k in np.unique(sh):
            m = np.nonzero(sh == k)[0]; c = p.fc[m]; c = c-(c*p.fa[m][:, None]).sum(0)/p.fa[m].sum(); _, E = np.linalg.eigh((c*p.fa[m][:, None]).T@c); a = E[:, 0]; q = p.fn[m]@a; lab[m] = np.where(q > .75, 1, np.where(q < -.75, 2, np.where(c@E[:, 1] > 1e-4, 3, 4)))
        return lab
    return np.zeros(p.nf, int)


def border(p, lab, s):
    for e, fs in p.edges().items():
        if len(fs) == 2 and lab[fs[0]] != lab[fs[1]]: s[e] = True
    return s


def put(p, s): p.o.data.edges.foreach_set('use_seam', s)


def tidy(p, w, kind):
    """no confetti: inside an island, patches of one class smaller than 0.3 m2 or 6 % take the island's main class; the rest get a seam"""
    z = zones(p, kind); cut = border(p, z, p.seams()); isl = p.comps(cut); w = w.copy(); ia = np.bincount(isl, p.fa)
    for _ in range(3):
        g = p.comps(border(p, w, cut.copy())); ga = np.bincount(g, p.fa); main = np.zeros(len(ia))
        for k in range(len(ia)): m = isl == k; u = np.unique(w[m]); main[k] = u[np.argmax([p.fa[m & (w == q)].sum() for q in u])]
        small = (ga[g] < .3) | (ga[g] < .06*ia[isl]); w = np.where(small, main[isl], w)
    put(p, border(p, w, cut)); return w


def select(parts):
    for o in bpy.data.objects: o.select_set(False)
    for p in parts: p.o.hide_set(False); p.o.select_set(True)
    bpy.context.view_layer.objects.active = parts[0].o; bpy.ops.object.mode_set(mode='EDIT'); bpy.ops.mesh.select_all(action='SELECT')


def unwrap(parts):
    select(parts); bpy.ops.uv.unwrap(method='ANGLE_BASED', fill_holes=True, correct_aspect=False, margin=0); bpy.ops.object.mode_set(mode='OBJECT')


def pct(v, w, q): o = np.argsort(v); c = np.cumsum(w[o]); return v[o][min(np.searchsorted(c, q*c[-1]), len(o)-1)]


def stretch(p, isl, uv):
    """per island (95th percentile anisotropy, 95 / 5 percentile length scale, flipped share)"""
    a, b, _, _, det = p.singular(uv); it = isl[p.tf]; out = {}
    for k in np.unique(it):
        m = (it == k) & (p.ta > 1e-9)
        if not m.any(): out[k] = (1, 1, 0); continue
        an, ar, w = a[m]/np.maximum(b[m], 1e-12), a[m]*b[m], p.ta[m]; s = np.sign(np.sum(det[m])); out[k] = (pct(an, w, .95), math.sqrt(pct(ar, w, .95)/max(pct(ar, w, .05), 1e-12)), float(w[det[m]*s < 0].sum()/w.sum()))
    return out


def flips(p):
    isl = p.comps(p.seams()); a, b, _, _, det = p.singular(p.uv()); it = isl[p.tf]; c = p.V[p.tv].mean(1)
    for k in np.unique(it):
        m = it == k; s = np.sign(det[m].sum()); j = np.nonzero(m & (det*s < 0) & (p.ta > 1e-7))[0]
        w = np.nonzero(m & (a*b < 1e-3*np.median((a*b)[m])) & (p.ta > 1e-7))[0]
        if len(w): print('FLIP zero', p.name, k, len(w), 'of', m.sum(), 'area %.4f' % p.ta[w].sum(), 'island %.3f' % p.ta[m].sum(), c[w[0]].round(2), L.NOSE_X-c[w[0], 0])
        if len(j): print('FLIP', p.name, k, len(j), 'area %.3f' % p.ta[j].sum(), 'x', (L.NOSE_X-c[j, 0]).round(2)[:6], 'y', c[j, 1].round(2)[:6], 'z', c[j, 2].round(2)[:6])


def recut(p, isl, bad, ang):
    """seams by rule inside the islands `bad`: edges that fold more than `ang` degrees, and round faces that came out flipped or without area"""
    s = p.seams(); a, b, _, _, det = p.singular(p.uv()); it = isl[p.tf]; odd = np.zeros(p.nf, int)
    for k in bad: m = it == k; q = m & ((det*np.sign(det[m].sum()) < 0) | (a*b < 1e-3*np.median((a*b)[m]))) & (p.ta > 1e-6); odd[p.tf[q]] = 1
    if odd.sum() < .2*p.nf: s = border(p, odd, s)
    for e, fs in p.edges().items():
        if len(fs) == 2 and isl[fs[0]] in bad and np.dot(p.fn[fs[0]], p.fn[fs[1]]) < math.cos(math.radians(ang)): s[e] = True
    put(p, s)


def charts(p, isl, bad):
    """last resort for what is still stretched: faces grouped by the nearest of 6 axis directions of the island's own frame"""
    lab = np.full(p.nf, -1)
    for k in bad:
        m = isl == k; C = (p.fn[m]*p.fa[m][:, None]).T@p.fn[m]; _, E = np.linalg.eigh(C); d = p.fn[m]@E; j = np.argmax(np.abs(d), 1); lab[m] = 2*j+(d[np.arange(len(j)), j] > 0)
    s = p.seams()
    for e, fs in p.edges().items():
        if len(fs) == 2 and min(lab[fs[0]], lab[fs[1]]) >= 0 and lab[fs[0]] != lab[fs[1]]: s[e] = True
    put(p, s)


def lay(p, isl, w, uv):
    """scale islands to world size x weight and turn them so that aircraft X runs along U or V (else the tightest box)"""
    it = isl[p.tf]; _, _, Pu, Pv, det = p.singular(uv); lf = np.empty(len(p.o.data.loops), int); lf[p.tl.ravel()] = np.repeat(it, 3)
    for k in np.unique(it):
        m = it == k; A = p.ta[m].sum(); a = np.abs(det[m]).sum()/2; li = lf == k; q = uv[li]
        if a < 1e-9*A or len(q) < 9 and (np.abs(det[m]).max()/max(np.abs(det[m]).min(), 1e-30) > 1e6*p.ta[m].max()/max(p.ta[m].min(), 1e-12)):      # slivers the unwrapper gave up on: laid flat in their own plane
            nn = (p.tn[m]*p.ta[m][:, None]).sum(0); e1 = np.cross(nn, (.3, .5, .81)); e1 /= np.linalg.norm(e1); e2 = np.cross(nn/max(np.linalg.norm(nn), 1e-12), e1); lv = np.empty(len(p.o.data.loops), int); p.o.data.loops.foreach_get('vertex_index', lv); v = p.V[lv[li]]; uv[li] = np.column_stack((v@e1, v@e2)); uv[li] -= uv[li].mean(0); uv[li] *= w[isl == k][0]*.02; continue
        s = math.sqrt(A/a)*w[isl == k][0]; gx = np.array([(Pu[m, 0]*np.abs(det[m])).sum(), (Pv[m, 0]*np.abs(det[m])).sum()]); g = np.linalg.norm(gx)/np.abs(det[m]).sum()*math.sqrt(a/A)
        if g > .5 and not p.name.startswith('kc10_wing_panel'): th = -math.atan2(gx[1], gx[0])
        else:
            best = None
            for d in range(0, 90, 2):
                r = math.radians(d); R = np.array([[math.cos(r), -math.sin(r)], [math.sin(r), math.cos(r)]]); e = np.ptp(q@R.T, axis=0); best = min(best or (9e9, 0), (e[0]*e[1], r))
            th = best[1]
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); uv[li] = (q-q.mean(0))@R.T*s*.02
    return uv


def atlas(k, parts, W, rep):
    cfg = S.SETS[k]; size = cfg['size']; pad = S.PAD[size]
    for step, ang in enumerate((55, 35, 22, None, 0)):
        unwrap(parts); left = 0; worst = []
        for p in parts:
            isl = p.comps(p.seams()); st = stretch(p, isl, p.uv()); ar = np.bincount(isl, p.fa); bad = [q for q, (an, a, fl) in st.items() if an > BAD['aniso'] or a > BAD['area'] or fl > .001]; left += len(bad)
            worst += [(*(round(float(v), 2) for v in st[q]), round(float(ar[q]), 2), p.name) for q in bad]
            if bad and ang: recut(p, isl, bad, ang)
            elif bad and ang is None: charts(p, isl, bad)
        worst.sort(key=lambda w: -w[3]); [flips(p) for p in parts if '--debug' in S.args()]; S.say(k, 'unwrap pass', step, 'stretched islands', left, worst[:5])
        if not left: break
    for again in (0, 1, 2, 9):                                     # quick box packing while folded islands are being cut, the tight packing once at the end
        n_isl = 0
        for p in parts: isl = p.comps(p.seams()); n_isl += int(isl.max()+1); p.set_uv(lay(p, isl, W[p.name], p.uv()))
        select(parts); bpy.ops.uv.select_all(action='SELECT')
        bpy.ops.uv.pack_islands(rotate=True, rotate_method='CARDINAL', scale=True, margin_method='FRACTION', margin=(pad+1.5)/size, shape_method='CONCAVE' if again == 9 else 'AABB', merge_overlap=False)
        bpy.ops.object.mode_set(mode='OBJECT'); S.say(k, 'packed', n_isl, 'islands'); R = S.Raster(parts, size)
        if again == 9: break
        if R.clash < 20: continue
        for p in parts:                                            # islands that fold over themselves: cut by direction, else by a small angle, and lay out again
            if p.name in R.bad: isl = p.comps(p.seams()); bad = set(isl[list(R.bad[p.name])]); S.say('folded over itself', p.name, len(bad)); charts(p, isl, bad) if again == 0 else recut(p, isl, bad, 12)
        unwrap(parts)
    ids = np.full(size*size, -1, np.int32); base = 0; tot = {}; An, Ar, Wt = [], [], []; lo, hi = 9, -9; per = {}
    for p, m, t, w in R.slices(): isl = p.comps(p.seams()); ids[R.pix[m]] = base+isl[p.tf[t]]; base += isl.max()+1
    for p in parts:
        uv = p.uv(); lo, hi = min(lo, uv.min()), max(hi, uv.max()); a, b, _, _, det = p.singular(uv); ok = p.ta > 1e-8; g = np.sqrt(np.abs(det)/2/np.maximum(p.ta, 1e-12))*size; f = W[p.name][p.tf]; An.append((a/b)[ok]); Ar.append((g/f)[ok]); Wt.append(p.ta[ok])
        for q in np.unique(f): j = ok & (f == q); x = tot.setdefault(float(q), [0, 0]); x[0] += p.ta[j].sum(); x[1] += (g*p.ta)[j].sum()
        per[p.name] = round(float((g*p.ta)[ok].sum()/p.ta[ok].sum()), 1)
    An, Ar, Wt = map(np.concatenate, (An, Ar, Wt)); I = ids.reshape(size, size); touch = 0
    for dy in range(0, pad+1):
        for dx in range(-pad, pad+1):
            if (dy, dx) <= (0, 0) or dx*dx+dy*dy >= pad*pad: continue
            A = I[:size-dy, max(0, -dx):size-max(0, dx)]; B = I[dy:, max(0, dx):size+min(0, dx)]; touch += int(((A >= 0) & (B >= 0) & (A != B)).sum())
    rep[k] = dict(size=size, pad=pad, objects=len(parts), triangles=int(R.off[-1]), islands=n_isl, fill=round(len(R.pix)/size**2, 3), texels_per_meter={str(q): round(v[1]/v[0], 1) for q, v in sorted(tot.items())}, area_m2={str(q): round(v[0], 1) for q, v in sorted(tot.items())},
                  stretch_aniso={q: round(float(pct(An, Wt, v)), 3) for q, v in (('p50', .5), ('p95', .95), ('p99', .99))}, density_p5_p95=[round(float(pct(Ar, Wt, v)), 1) for v in (.05, .95)], overlap_texels=R.twice, overlap_texels_other_place=R.clash, overlap_objects={f'{a} / {b}': v for (a, b), v in R.pairs.items()},
                  texel_pairs_closer_than_pad=touch, texels_per_meter_by_object=per)
    print('UV REPORT', k, json.dumps({q: v for q, v in rep[k].items() if q != 'texels_per_meter_by_object'}))
    if lo < 0 or hi > 1: S.die('UVs outside 0..1')


def main():
    out = S.opt('--out'); os.makedirs(out, exist_ok=True); S.frame(100); vis = S.visual()
    for o in vis:
        if o.data.users > 1: S.die(f'{o.name}: shared mesh data')
        while o.data.uv_layers: o.data.uv_layers.remove(o.data.uv_layers[0])
        o.data.uv_layers.new(name='UVMap'); o.data.uv_layers.active = o.data.uv_layers['UVMap']
    parts = [S.Part(o) for o in vis]; N0 = {p.name: (p.N, p.V, p.tv) for p in parts}; S.materials(parts); cls = S.classify(parts); S.say('objects', len(parts)); W = weights(parts, cls); S.say('weights'); rep = {}
    for p in parts: W[p.name] = tidy(p, W[p.name], cls[p.name]['kind'])
    for k in (S.opt('--set') or ','.join(S.SETS)).split(','): atlas(k, [p for p in parts if S.set_of(p.name) == k], W, rep)
    worst = 0.                                                     # the custom normals (part_fuselage.shade, normals_from) must come through edit mode unchanged
    for o in vis:
        q = S.Part(o); n, v, t = N0[o.name]
        if q.N.shape != n.shape or not np.array_equal(t, q.tv) or np.abs(q.V-v).max() > 1e-5: S.die(f'{o.name}: mesh changed by the UV stage')
        a = float(np.degrees(np.arccos(np.clip((q.N*n).sum(1)/np.maximum(np.linalg.norm(q.N, axis=1)*np.linalg.norm(n, axis=1), 1e-9), -1, 1))).max()); worst = max(worst, a)
        if a > .1: S.die(f'{o.name}: corner normals changed by {a:.3f} deg')
    S.say('NORMALS and vertices unchanged, largest difference %.4f deg, custom normals on the body: %s' % (worst, bpy.data.objects['kc10_fuselage_body'].data.has_custom_normals)); json.dump(rep, open(os.path.join(out, 'uv_report.json'), 'w'), indent=1, default=float); S.save_blend(out); S.say('UV done')


if __name__ == '__main__':
    try: main()
    except Exception: import traceback; traceback.print_exc(); S.die('uv_kc10 failed')
