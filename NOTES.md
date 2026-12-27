<!-- VMFA-224 Skunkworks, coffeeware: see LICENSE -->
# How the model is built

The whole aircraft is made by Python scripts in Blender. `layout.py` holds the shared numbers, `ref/dims.json` the measured ones with source and confidence. `build.py` runs all stages in order; the stage scripts say at the top how to run them alone.

An "argument" or "value" is a DCS draw argument: a number from -1 to 1 with which the game moves a part. In the Blender files, frame 100 is value 0 and frame 200 is value 1.

## Frames

| Frame | Axes |
|---|---|
| Reference (`ref/`) | x meters aft of the nose tip, y left, z above the center of the body circle |
| Model (Blender) | +X forward, +Y left, +Z up; the nose is at X 28.80 |
| DCS | (forward, up, right) = model (X, Z, -Y) |

The wing is built in its flight shape: the tip stands 0.90 m higher than in Boeing's drawing.

## Stages

| Stage | Script | What it does |
|---|---|---|
| build | `build_kc10.py`, `parts/` | Fuselage, wing, tail, engines and gear, connectors, 17 collision shells |
| uv | `stages/uv_kc10.py` | One texture layout each for body, wing and engines |
| paint | `stages/paint_kc10.py` | Base colors and markings of 87-0119, 60th AMW, Travis |
| detail | `stages/detail_kc10.py` | Panel lines, rivets, grime, normal and RoughMet maps |
| hose | `stages/add_hose.py` | Hose, coupling and basket; line from `hose_geom.py`, shapes from `bake_kc10.py` |
| lights | `stages/lights_kc10.py` | Lenses; with the exporter add-on also the light sprites (`add_fake_lights.py`) |
| motion | `stages/add_motion.py` | Turning fans, described in `motion_kc10.py` |
| checks | `stages/check_assembly.py`, `check_hose.py` | Measure the finished file against `layout.py` and `entry.lua` |
| boom | `stages/add_boom.py`, `check_boom.py` | Second type: boom live, hose stowed |
| lod | `stages/lod_kc10.py` | Three lower levels of detail |
| finish | `stages/finish_kc10.py` | Last check, exporter materials, `.edm` file |

`stages/hose_bake_kc10.json` is the output of `bake_kc10.py`. Run it again when the hose in `layout.py` changes. The masks in `stages/paint_art/` are the output of `paint_art.py`.

The levels of detail change at 300, 1,000 and 3,000 m. They hold about 79,000, 30,000, 11,600 and 6,000 triangles in the hose type and about 82,000, 29,000, 10,600 and 5,000 in the boom type.

## Values that move parts

| Value | Hose type | Boom type |
|---|---|---|
| 0, 3, 5 | Nose, right and left gear; the center leg moves with 5 | Same |
| 41 | Fans of both wing engines | Same |
| 42 | Hose out, 0 to 1 | 0 to 0.7 lowers the boom, 0.741 to 1 extends the tube by 6.4 m |
| 43, 44 | Swing of the hose at the exit, 10° per unit | Boom up and right, 12.5° per unit |
| 73, 74 | Not used | Pilot director lights, left and right strip |
| 208, 209 | Right and left landing light | Same |
| 370, 371 | Second link of the fans, stays at 0 for these types | Same |
| 950 to 952 | Extra hose shapes | Not used |

## Hose

The hose leaves the body 1.0 m to the right of the centerline, beside the boom pivot. Its full length to the rim of the basket is 22.2 m; the free basket hangs 21.7 m behind and 3.9 m below the exit. The line comes from one photo of a free hose and nine photos with a receiver in contact.

The chain of links starts at the basket and runs forward into the body, so the basket always sits where the connector `Drogue1` is. The hose keeps 40 links; the last piece in the tunnel is fixed and hides the end of the sliding hose.

## Boom

The real boom has an H tail and no ruddervators. The elevator stays level while the boom goes down. At contact (value 42 at 0.9) the nozzle is 29.75° below the pivot and the tube is 3.9 m out. The game steers with the connectors `AIR_REFUELING_BOOM` and `AIR_REFUELING_BOOM_JOINT`.

Only one lamp per strip is lit at a time. Value 73 lights the left strip from front to rear, value 74 the right strip from rear to front.

## Fans

Each wing engine has 38 blades. They make three turns while value 41 runs from 0 to 1. More turns would look like a fan that stands still or runs backwards at 60 pictures per second. The game holds value 41 still on the ground and with the gear down. The tail engine has a dark disc 2 m inside the intake and no fan.

## Lights

| Light | Place | Basis |
|---|---|---|
| Red and green position lights | Front corner of the wing tips | Photos |
| Red beacon, top | 24.4 m aft of the nose | Photo, ±0.5 m |
| Red beacon, belly | 18.0 m aft of the nose | By eye, ±1 m |
| Landing lights | Just ahead of the wing root | Photos |
| White lights at the wing tips, the tail end and the fin tip | | Guess, not seen in a photo |

The lamps that shine on the fin at night are not part of the model. They are light sources in `entry.lua`.

## Known differences from the real aircraft

- The flaps, slats, ailerons, spoilers, rudders and elevators do not move.
- The wing pods that 87-0119 carries are left out.
- The folding directions of the gear and the inside of the hose tunnel are estimates.
- The colors of the inner boom tube are taken from photos up to 4.4 m from the nozzle; the rest is a guess.
