<!-- VMFA-224 Skunkworks, coffeeware: see LICENSE -->
# rlib: how to use it

Helpers for modeling by script. The docstrings have the details; the files in `parts/` are the examples.

`import rlib as R` (parts/ scripts: put `ROOT/tools` and `ROOT` on sys.path). You own a bmesh (`b = R.new()`), helpers add CLOSED, outward
shells to it, `R.make_object` links it. No modifiers, booleans or unwrap; seams and sharp edges are marked. +X FORWARD, +Y left, +Z up, m.
Drawings count x AFT of the nose: always convert with `layout.X(x)`. **Cabin windows, slat and panel lines are paint: no geometry.**

**Fuselage = double lobe.** `T = R.table([(x_aft, r_up, z_up, r_lo, z_lo[, blend]), ...], 'pchip')`, then
`R.loft(b, [R.lobe_ring(layout.X(a), *T(a), count=72) for a in ...])`. `double_lobe(...)` is the same section as 2D [(y, z)].
z_up / z_lo = circle CENTER heights (z_up >= z_lo). blend = half height (m) of the faired band at the floor crease; 0 = crisp
(then `sharp=[count//4, 3*count//4]`). Index 0 belly, count/4 left crease, count/2 crown: NOT the widest point. Raises if the
circles do not reach each other; one circle inside the other (nose, tail cone) gives the plain union, no crease. Round nose:
`table(..., nose=x_of_nose)` with radii from 0; first ring at x 0.015, `cap0='point'` (radii must be > 0 at every ring).

| Airliner helpers | |
| --- | --- |
| `P = Planform(rows, te, camber, n, brk, winglet, axis, tip)` | rows `(y, x_le, x_te, z, twist_deg, thickness_ratio)`, left side. Straight edges between rows (a row = a kink), z / twist / thickness smooth. `te` in METERS. `axis='z'`: fin or vertical pylon, rows `(z, x_le, x_te, y, toe, tc)`. Tails: `camber=0`. Add `layout.flex_z(y)` to z yourself |
| `P.build(b, n=40, keep=[...])` | adds the solid; every row gets a ring; put flap side cuts in `keep` |
| `P.chord(y, f)`, `P.skin(y, f)` -> (upper, lower), `P.at(y)`, `P.ring(y)` | hinge points; where a pylon or fairing meets the skin |
| `winglet=dict(tip=(x_le, y, z), chord=, tc=, blend=, base=(x_le, chord))` | last row = CORNER of wing line and winglet line; edges rounded over `blend` m each side; `base` = narrower winglet root |
| `cut_flap(wing, y0, y1, hinge0, hinge1, gap, side_gap, nose, normal)` -> `(bmesh, Hinge)` | flap, aileron, elevator, rudder (`normal=(0,0,1)`, y0 / y1 = z): own solid with round nose in a slot that follows it |
| `fairing(b, p0, p1, rows, close=(a, b), count, n)` | flap track / belly fairing, pylon, banjo fairing, canoe: rows `(s, half_width, above, below[, m_top, m_bot])` along p0 -> p1; `close` rounds the ends over a, b meters |
| `nacelle(b, origin, r_lip, throat, fan, outer, nozzle, te, scarf, sections)` | hollow cowl, one closed ring. origin = axis at the TOP lip, x aft of it as drawn. `outer=dict(top=, bottom=, width=)` + `sections=[(x, section_AA), ...]` = a non-round cowl. Short fan duct: end `outer` at the fan cowl; core cowl = `revolve(closed=True)`, plug = `exhaust_plug`. Raises if the duct breaks through |
| `loft_sections(b, [(x, pts), ...], n, count, half, origin)`, `section_ring` | body through arbitrary closed sections, resampled by arc length. `half=True`: drawn half sections `[(z, half_width)]`, the dims.json format |
| `fan(b, origin, x, r)`, `exhaust_plug(b, origin, x, r, r_plug, length)` | dark inserts: put them in a separate `..._dark` object |
| `table(rows, kind, breaks, nose=x)` | with `nose=`: interpolates over sqrt(distance): a ROUND nose from rows that start at 0 |
| `xring(x, half_w, z_top, z_bot, z_wide, count, m_top, m_bot)` | fuselage ring. Index 0 belly, count/4 left, count/2 crown |
| `depth_inside(points, bvh(body))` | bury test: >= 0.05 for every point of a root ring |

| General helpers | |
| --- | --- |
| `table(rows, kind)` -> `f(x)`, `spread(a, b, n, ends, keep)`, `rings_between` | spline PARAMETERS, not rings. kind `catmull`, `pchip` (no overshoot), `cubic` (best highlights), `linear` |
| `hull_section`, `superellipse`, `rounded_poly`, `rect`, `circle`, `resample`; `supercritical`, `naca4`, `place_airfoil` | 2D sections (airfoil `te` is a CHORD FRACTION here) |
| `loft(b, rings, sharp, seam, sharp_rings, cap0, cap1, cap_depth)` | caps `flat round tip point open` |
| `sweep`, `tube(b, pts, r, sides, bend)`, `revolve(b, [(s, r)], seg, origin, axis, closed, warp)`, `tire`, `hub`, `box` | gear, struts, round parts |
| `cut_control` | as cut_flap but a flat slot wall: leaves an opening of nose radius + gap. Prefer `cut_flap` |
| `cut_well(b, outline, direction, depth, floor)`, `cut_door(skin, outline, direction, thick, gap, hinge_edge)`, `cut_spoiler` | gear wells and doors: `skin = b.copy()` BEFORE cut_well; two calls = two leaves |
| `bridge`, `fix_outward`, `join`, `mirrored`, `transform`, `bvh`, `project_ring` | joins; right side = `R.mirrored(b)`, never a negative scale |
| `make_object(name, b, mat, parent, pivot, sharp_deg)` | name `kc10_<family>_<part>`; family fuselage (incl. the STOWED boom), wing, tail (fin, stabilizer, the TAIL ENGINE duct + banjo fairing), engines (the two wing nacelles + pylons), gear, hose (hose + basket) (`test` for throwaways): anything else raises, so does `kc10_boom_*` (put the boom in `fuselage`); `pivot = hinge.matrix()` |
| `normals_from(obj, skin)` | the uncut skin's shading around flaps, doors, spoilers |
| `check_object`, `check_scene(open_ok, budget)` | raises with every fault; lists meshes with other names as NOT CHECKED |

Wing order: build -> `skin = w.copy()` -> cut_flap / cut_spoiler -> make_object(sharp_deg=40) -> normals_from(o, skin) -> check_scene.

## Gotchas
- `make_object` and `join` FREE the bmesh (`free=False` keeps it): mirror BEFORE making the left object.
- Triangles, per piece: `fairing` defaults ~2,400, `count=20, n=8, close_seg=5` ~700; 26-blade fan ~2,000 (`blades=`); nacelle seg=56 ~4,900
  (`seg`, `n_out`, `lip_seg`); 44-ring wing half ~7,700 (`n=28` points per side). Two of each: plan against `layout.BUDGET`.
- `z` of a Planform row = chord line at 25 % chord (`z_at`), not the leading edge or the skin.
- `tip='round'`: outermost point exactly on the last row, but LE and TE corners end ~half that roll earlier (3-6 cm on the fin).
- Fairings and pylons: bury at least 50 mm; no coincident faces. Do not let a buried part come out of the other side of a thin wing.
- The plane of a cut must pass through solid wing: hinge at 0.65-0.80 chord. Side cuts of neighbors: leave >= 0.1 m between them.
- `fairing` pointed ends lie at mid height of the last row, not on the line. A fast change in any profile row shows as a dent.
- `nacelle`: dims.json gives sections as `[z, half_width]` (top to bottom). Leave out bottom rows closer to the lip than ~0.3 m (scarf).
- Hinge.matrix(): local Y runs p0 -> p1 (y0 < y1): positive rotation = trailing edge UP on the left wing. Right side: mirror p0, p1 yourself.
- Outlines for wells, doors, spoilers: convex, wholly on the skin; the outermost skin facing `direction` is cut. Verts within 1 mm of a cut
  plane snap onto it: no real detail below 2 mm.
- Wells: check depth against the other skin yourself; self-crossing shells are found by sampling (> 5 % fails, less warns: treat a warn as a fault).
- Round nose loft: first rings at 0.015, 0.06, 0.14, 0.27 m, then `spread(..., 'start')`, `cap0='point', cap_depth=.015`.
- Objects may be posed when checked; separate shells in one object may interpenetrate. Nothing needs auto smooth; the exporter reads corner normals.

- `lobe_ring` blend widens the body a little at the crease only; it changes neither crown, belly nor the circles outside the band.

## Renders
`blender -b F.blend -P tools/render_r.py -- --out DIR --clay --views receiver,underside`
Views: receiver receiver_close receiver_wait hose_station basket_close boom_stowed front34 rear34_left_low side_left top underside front
gear_nose gear_main_left gear_center engine_left engine_left_rear engine_tail engine_tail_rear nose_close tail_close wing_root_left; `demo` fits any scene.
`receiver` = 20 m behind the centerline basket, 1 m below it, looking at basket, hose and aft belly; `receiver_close` 6 m behind it; `receiver_wait` = 25 m behind
the left wingtip, level; `hose_station` = close on the hose exit and the stowed boom from below and behind; `engine_tail` = the fin-base intake from the front quarter.
`--only kc10_wing`, `--hide PREFIX`, `--wire`, `--cam "n=x,y,z:tx,ty,tz:lens"`, `--args "0=1,3=1,5=1"`, `--res 1280x720`,
`--layout FILE` (a path that does not exist = placeholders). `--clay --cull-show`: back faces RED, any red is a fault.
side_left / top / underside frame the baskets too (the basket trails about 22 m behind the exit): hide them with `--hide kc10_hose` for a plain airframe.
Cameras come from `layout.py` through `frame.py` (names it reads: frame.py docstring).

## layout.py names the tools read (all optional)
NOSE_X LENGTH HALF_SPAN FDL_Z GROUND_Z_MAIN FUSE_TOP FIN_TOP; ENGINE = dict(y, lip_x, axis_z, length, diameter) = the LEFT wing nacelle (right = mirror);
TAIL_ENGINE = dict(lip_x, axis_z, length, diameter[, y=0]) = the engine in the fin base, intake lip to exhaust, on the centerline;
CDS = dict(exit=(x, y, z)[, basket=(x, y, z)]) = the hose exit on the belly (model coordinates);
BASKET = (x, y, z), or HOSE = dict(basket=...), or CDS['basket'] (first one found) = the basket in trail;
GEAR = dict(nose_x, main_x, main_y[, center_x]), BOOM = dict(pivot=), WING_PLANFORM, flex_z(y), COLLISION_SHELLS, VIEW (keys boom basket hose_exit wingtip engine
tail_engine nose_gear main_gear center_gear wing_root nose tail). `lip_x` / `nose_x` / `main_x` / `center_x` = meters aft of the nose; `axis_z`, CDS, BASKET, BOOM, VIEW =
model coordinates. Placeholders (frame.py): nose x = +27.7, length 55.35, half span 25.2, crown +3.0, fin top +13.1, ground -4.6; wing nacelle y 8.0 (lip 20.5 aft, 6.2 long, 2.9 across,
axis z -2.4); tail engine lip 41.5 aft, 11.0 long, 3.2 across, axis z +4.6; hose exit 44 aft, y -0.6, z -2.5; basket 22 m behind the exit and 6 m below it; boom pivot 47.5 aft.

## Acceptance against the drawings
`$B -b F.blend -P tools/ortho_check.py -- --out DIR --only kc10_wing` (~9 s): overlay_side / top / front.png + a table per region:
worst outside (+), worst inside (-), where, median, 95 %, share of the drawn outline found. Limit 0.15 m (`--limit`).
- Needs `ref/ORTHO.md` + `ref/img/ortho_*.png` (+ `_sil`). Known drawing errors go in its json block as
  `"notes": {"side/main gear": "why"}` (region names as printed): shown, not judged.
- Regions: nose, crown, belly, tail cone, fin, fin tip, stabilizer (tip), wing edges, wingtip, gear, `engine` (wing nacelle) and `tail engine` (side view; top: `engine L`, `engine R`; front: `engine L`, `engine R`, `tail engine`; the tail engine has no top-view region, it lies inside
  the fuselage outline; its regions belong to family `tail`). In the side view a point near both goes to the nearer axis. Boxes come from layout.py: fill in ENGINE, TAIL_ENGINE, HALF_SPAN,
  LENGTH, FUSE_TOP, FIN_TOP, GEAR, WING_PLANFORM before trusting which region a fault is named after.
- The flight bend `layout.flex_z` is taken out of kc10_wing_* (per vertex) and kc10_engine* (per vertex, at ENGINE y, so the nacelle stays rigid;
  pylons belong in kc10_engines_*). `--no-flex` compares as built. Other families (so the tail engine) are not shifted.
- The hose family is HIDDEN unless `--with-hose` (a hose in trail is not in the drawings). The stowed boom has no region.
- With `--only`, model outline INSIDE the drawing's silhouette is not judged (another part may hide it): look at the overlay. A part that lies inside the
  fuselage silhouette in the side view, or under the wing chord in the top view, has no outline there to judge.

Self tests: `blender -b --python-exit-code 1 -P tools/test_rlib.py`, `... -P tools/test_ortho.py -- --tmp DIR`. The second one and `ortho_check.py` need a Python with NumPy and Pillow; `--python PROGRAM` names one.
