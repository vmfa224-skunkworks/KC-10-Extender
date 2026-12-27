<!-- VMFA-224 Skunkworks, coffeeware: see LICENSE -->
# Orthographic reference images (Boeing DC-10-30 CAD, tanker parts added)

Neither the drawing nor the images are in this repository. To build them, download Boeing's airport-planning CAD of the DC-10-30 (address in `SOURCES.md`) to `ref/docs/dwg/dc1030/`,
then run `tools/ref_kc10_cad.py` (reads `dc10-30a.dxf`, writes the outlines in meters to `ref/ortho_vectors.json`) and `tools/ref_kc10_ortho.py` (draws the images into `ref/img/`). **Gray = Boeing CAD. Blue = added from photo measurements** (stowed boom,
boom tail, boom operator station) **or from printed gear sizes** (wheels and legs; leg shapes are only symbols). Airliner windows and the bulk cargo door are removed;
the main cargo door, the two real windows and the hose mouth (small oval, x 44.1) are drawn as lines. The hose itself is not drawn.

**All three images: 40.0 pixels per meter. Pixel (0,0) = top left.**
World here: `x_aft` = meters aft of the nose tip, `y` = meters left of the centerline (Blender +Y), `z` = meters above the reference line
(center of the body circle, radius 3.010 m). Blender X = (your nose X) - x_aft.

| file | size px | nose tip | centerline / reference line | pixel from world | view |
|---|---|---|---|---|---|
| `img/ortho_side.png` | 2400 x 800 | (80, 556): x_aft 0, z -0.40 | z=0 is row 540 | px = 80 + 40*x_aft ; py = 540 - 40*z | from the LEFT side, nose at image left |
| `img/ortho_top.png` | 2400 x 2080 | (80, 1040) | centerline is row 1040 | px = 80 + 40*x_aft ; py = 1040 + 40*y | from above, nose at image left, LEFT wing at the BOTTOM |
| `img/ortho_front.png` | 2080 x 800 | (1040, 556) | centerline column 1040, z=0 row 540 | px = 1040 + 40*y ; py = 540 - 40*z | from the front, aircraft LEFT wing at image RIGHT |

`*_sil.png` = same frame, pure black silhouette on white (use these for automatic outline differences).

```json
{"px_per_m": 40.0,
 "side":  {"file": "img/ortho_side.png",  "sil": "img/ortho_side_sil.png",  "nose_px": [80, 556],   "origin_px": [80, 540],   "x_axis": "x_aft", "y_axis": "z"},
 "top":   {"file": "img/ortho_top.png",   "sil": "img/ortho_top_sil.png",   "nose_px": [80, 1040],  "origin_px": [80, 1040],  "x_axis": "x_aft", "y_axis": "-y_left"},
 "front": {"file": "img/ortho_front.png", "sil": "img/ortho_front_sil.png", "nose_px": [1040, 556], "origin_px": [1040, 540], "x_axis": "y_left", "y_axis": "z"},
 "notes": {}}
```

Ground line: not drawn. Tires touch at z -5.27 (nose, x 8.50) and -5.22 (mains x 30.57, center x 31.33): rows 751 and 749.

## How far to trust each
- **Side: high.** Length 55.38 against 55.35 printed, fin tip within the printed clearance range. Ten side-on photos of real KC-10s fit these outlines at 1.7 to 3.9 px rms.
  Boom outline +-0.12, boom fins +-0.15, operator station +-0.3 in x.
- **Top: high.** Span 50.43 against 50.39 printed. A separate public-domain KC-10 silhouette (`img/plan_silhouette.jpg`), scaled by length only, overlaps it at 0.96 (area shared / area of both).
- **Front: high** for body, engines and tailplane, **medium** for the wing (its height, see 1).

## Known errors of the drawing
1. **Wing height.** The drawn tip is at z -0.04. Printed parked clearance (4.37 to 4.95 m) puts it at -0.85 to -0.27; in-flight photos put it near +0.85. `layout.py` keeps the DRAWN heights in its tables and adds `flex_z(y)` for flight, so `tools/ortho_check.py` compares like with like.
2. The CAD plan view puts door 2 at x 13.62 to 14.69; the side view, the printed station and photos say **14.13 to 15.20**. The side view is right.
3. The tail engine hides the top of the tail cone in the CAD. Its rounded end (x 49.8 to 52) and the half width behind x 47.25 come from photos, +-0.1.
4. The front view's fin tip is drawn flat 0.15 m lower at its corner than the side view; use the side view (12.475).
5. Wing engines: the print says y 8.18; the CAD cowl is toed in 1.4 deg, center y 8.21 behind the lip and 8.31 at its rear end. `layout.py`: 8.18 at the lip plus the toe.
   In the front view the tail engine cowl reaches z 6.28, in the side view 6.12: the side view is right.
6. The CAD front view of the wing gives upper and lower envelope, not a section: root thickness there includes twist and the flap fairing line.
7. Side view shows both wings, tailplanes and engines as one. Flap fairings, antennas, strakes and lights are NOT drawn: take them from `dims.json`.
8. The boom hides under the tail engine in the top view; only its end and the edges of its two fins show. It is not in the front view.
9. Short stubs at the rear lower lip of the cowls and the line on the engine at z -2.44 are leftovers of the CAD.
