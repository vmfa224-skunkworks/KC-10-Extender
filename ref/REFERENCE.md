<!-- VMFA-224 Skunkworks, coffeeware: see LICENSE -->
# KC-10A Extender with centerline hose and drogue: reference numbers

Meters and degrees. **x** aft of the nose tip, **y** left of centerline, **z** above the center of the body circle (crown +3.01, keel -3.01). x = (Boeing body station - 239 in) * 0.0254.
Letters: **D** drawing (Boeing DC-10-30 CAD or Boeing's DC-10 airport planning document), **P** published, **M** measured in photos by camera fit, **E** estimate.
Everything a script needs is in `dims.json` with source and confidence. The outline drawings are described in `ORTHO.md`, the pictures and documents in `SOURCES.md`; file names below refer to that list. The pictures themselves are not in this repository.

**Does a DC-10 number transfer to the KC-10A?** Yes for every D number here unless marked: the KC-10A is a DC-10-30CF airframe, the published length and span are the same to 2 cm, and ten photos of
real KC-10s fit the drawing at 1.7 to 3.9 px. Not transferred: cabin windows, lower cargo doors (not checked), bulk cargo door, passenger-door striping, ground attitude at tanker weights.

## Read this first
1. **The hose is not on the centerline.** It leaves about 1.0 m to the RIGHT (starboard, y -1.0) of the boom, level with the boom pivot. "Centerline" only means "not a wing pod".
2. **No door.** The folded basket sits in a round tunnel mouth facing aft; its ring of ribs shows from behind.
3. **The boom tail is an H**: two fins that lean in at the top by about 28 deg, joined by an elevator whose halves rise outboard. No V-tail.
4. **The stowed boom ends 0.1 m behind the tail engine's cone** (x 55.5 against 55.38), not under it.
5. **The tail engine stands on its own short pylon above the body.** There is daylight under its front (x 41.7 to 43.2) and behind the pylon (50.6 on). The fin grows out of the engine, not out of the body.
6. **Three flap fairings a side** and **two strakes on each wing nacelle**.
7. The drawn wing is neither parked nor flying: see section 3.
8. The black nose cap is much smaller than the radome.
9. The CAD plan view has door 2 half a meter too far forward.
10. A crew in contact flies 3.4 to 6.3 m ahead of where the free basket hangs.

## 1. Overall
| | value | |
|---|---|---|
| length | 55.35 (181 ft 7.2 in); with the stowed boom 55.5 | D, M |
| body alone | 51.97 | D |
| span | 50.39 (165 ft 4 in); Air Force 50.41 (165 ft 4.5 in) | D, P |
| height | 17.70 (58 ft 1 in) Air Force; Boeing 17.42 to 17.86, nominal 17.55 | P, D |
| ground under nose / main / center gear | z -5.27 / -5.22 / -5.22 (level within 0.15 deg) | D |
| clearances | belly 2.24 to 2.54, nacelle .86 to 1.09, wing fairing 2.36, wing tip 4.37 to 4.95, stabilizer tip 7.14 to 7.57, tail engine inlet center 9.83 to 10.13 | D |
| take-off weight | 590,000 lb | P |

## 2. Fuselage
**Section** (D): a true circle, diameter 6.02. **Constant section**: crown x 10.5 to 33.1, sides to 33.7, keel to 37.68.

Nose (D):

| x | z_top | z_bot | half_width |
|---|---|---|---|
| 0 | -0.40 | -0.40 | 0.00 |
| 0.05 | -0.15 | -0.60 | 0.23 |
| 0.15 | 0.02 | -0.77 | 0.40 |
| 0.3 | 0.18 | -0.93 | 0.58 |
| 0.5 | 0.36 | -1.09 | 0.76 |
| 0.75 | 0.54 | -1.25 | 0.94 |
| 1 | 0.71 | -1.38 | 1.09 |
| 1.3 | 1.02 | -1.52 | 1.25 |
| 1.6 | 1.32 | -1.64 | 1.40 |
| 2 | 1.60 | -1.79 | 1.56 |
| 2.5 | 1.84 | -1.94 | 1.75 |
| 3 | 2.04 | -2.08 | 1.91 |
| 3.5 | 2.20 | -2.21 | 2.06 |
| 4 | 2.34 | -2.33 | 2.20 |
| 5 | 2.57 | -2.53 | 2.44 |
| 6 | 2.74 | -2.70 | 2.63 |
| 7 | 2.85 | -2.83 | 2.79 |
| 8 | 2.93 | -2.92 | 2.90 |
| 9 | 2.98 | -2.98 | 2.97 |

Tail (D; crown behind 49.85 and half width behind 47.25 from photos, +-0.1):

| x | z_top | z_bot | half_width |
|---|---|---|---|
| 33.2 | 3.01 | -3.01 | 3.01 |
| 34 | 3.00 | -3.01 | 3.01 |
| 35 | 2.97 | -3.01 | 3.00 |
| 36 | 2.93 | -3.01 | 2.99 |
| 37 | 2.89 | -3.01 | 2.97 |
| 37.68 | 2.85 | -3.01 | 2.94 |
| 38.5 | 2.81 | -2.99 | 2.91 |
| 39.5 | 2.76 | -2.91 | 2.86 |
| 40.5 | 2.71 | -2.78 | 2.77 |
| 41.5 | 2.66 | -2.62 | 2.65 |
| 42.5 | 2.60 | -2.42 | 2.51 |
| 43.6 | 2.54 | -2.19 | 2.32 |
| 44.5 | 2.49 | -1.98 | 2.12 |
| 45.5 | 2.43 | -1.71 | 1.86 |
| 46.5 | 2.37 | -1.43 | 1.60 |
| 47.5 | 2.31 | -1.15 | 1.35 |
| 48.5 | 2.24 | -0.88 | 1.13 |
| 49.5 | 2.14 | -0.60 | 0.91 |
| 50.5 | 2.06 | -0.32 | 0.68 |
| 51 | 2.02 | -0.08 | 0.55 |
| 51.5 | 1.85 | 0.29 | 0.42 |
| 51.9 | 1.45 | 0.80 | 0.08 |

The cone ends blunt and rounded at x 51.99, z 1.17.
- **Radome** joint x 0.65 (top) to 0.92 (sides and bottom), body gray. **Black cap** (M): x 0 to .59, 1.24 across.
- **Glazing** (D): six panes. Windshield x 1.07 to 1.90, z .70 to 1.22; side panes x 1.72 to 2.46 and 2.43 to 3.15, z .52 to 1.27. Light frames. Exact outlines: `ortho_vectors.json` (built as `ORTHO.md` describes), side chains 50, 49, 44.
- **Wing-body fairing** (D): x 19.6 to 39.8, bottom flat at z -2.97, rear point at z -2.18. The front lobe is fat and round.
- **Doors** (D, checked in photos): 1 (crew, both sides) x 4.65 to 5.47; 2 x 14.13 to 15.20; 3 x 25.94 to 27.01; 4 x 41.14 to 42.21; all z -.46 to 1.47. **Main cargo door, left only**: x 9.80 to 13.36, z -.46 to 2.25.
  Door 1 has a solid black outline, door 2 a dashed one, 3 and 4 a thin seam.
- **Windows** (M): two ovals a side, x 22.7 and 32.9, z .65, about .27 x .42, plus a small round one in each door.
- **Receptacle** (M, 3.5 px): slot x 3.55 to 4.20, z 2.1. Black outline x 2.27 to 4.80, half width .74 at the rear, narrower and rounded in front; cross bar x 2.75; center line with short cross ticks. White serial digits x 2.0.
- **Crown** (M, +-0.5): plate 6.3; blister 7.9; blades 9.3, 10.8; tall white blade 12.2; two lamps 14.15; disc on a post 17.6; blade 22.3; red beacon 24.4; flat white box 26.6; whip 28.5.
- **Boom operator station** (M, +-0.3): shallow tub x 38.6 to 41.6, 1.5 wide, bottom z -3.02. Its blunt rear face is the wide window, looking aft into an open dark recess x 41.3 to 43.1. One square side window x 39.7 to 40.5 in a white plate, with a small round lamp ahead of it.
- **Power unit exhaust** (M, +-0.4): right side of the tail, x 47.0 to 48.9, z -.2: bare metal, dark opening, soot behind.
- **Gear bays:** doors are closed on the ground except around the legs. Bay outlines were not measured.

## 3. Wing (D unless said)
| y | x_le | x_te | chord |
|---|---|---|---|
| 3.01 | 21.70 | 33.55 | 11.85 |
| 5 | 23.26 | 33.84 | 10.58 |
| 7.34 | 25.09 | 34.17 | 9.08 |
| 8.26 | 25.81 | 34.30 | 8.49 |
| 9.48 | 26.77 | 34.48 | 7.71 |
| 12 | 28.74 | 35.66 | 6.92 |
| 15 | 31.09 | 37.06 | 5.97 |
| 18.09 | 33.51 | 38.50 | 4.99 |
| 22.74 | 37.15 | 40.68 | 3.53 |
| 25.02 | 38.94 | 41.74 | 2.80 |

- Leading edge one straight line, 38.1 deg; quarter chord 35.2 outboard of the kink (published 35). Trailing-edge break y 9.48.
- **Tip:** square cut, chord 2.89 at y 25.21 (x 38.94 to 41.83). No winglet.
- Heights in the drawing: upper edge z -.65 at the body to +.04 at the tip; lower edge -2.05 at y 4.75, -1.14 at 9.73, -.58 at 19.06, -.24 at the tip.
- **Flight bend** (M, +-0.4): the tip in five flying photos stands at z .23, .65, .70, 1.01, 1.12 or 1.55; middle about .85, so +0.9 over the drawing and about +1.4 over a parked wing (from Boeing's tip clearance). At mid span (y 17) about +.45 (E, square law).
- Incidence and twist: not found; 3 deg at the root is E. Thickness by the front view: 1.65 root, .75 kink, .28 tip.
- Slats y 3.01 to 7.77 and 8.69 to 24.55, joints 11.5, 13.8, 16.1, 18.4, 20.7. Flaps y 3.01 to 7.34 and 9.48 to 17.66. **Inner aileron y 7.34 to 9.43, outer 18.09 to 22.74.** Spoilers y 4.09 to 7.14 and 10.25 to 17.14 (four panels).
- **Flap fairings** (M, +-0.4): y 6.3, 12.4, 16.3; deep flat blades, sharp lower rear corner.

## 4. Tail (D)
- **Fin:** leading edge straight (45.37, 6.29) to (50.99, 12.07), 44.2 deg, small fillet at the foot from x 44.79, rounded front corner; flat tip z 12.475, x 52.2 to 54.29; trailing edge down to (51.72, 6.62). Rudder front (49.34, 6.64) to (53.08, 12.475), second hinge line (50.52, 6.64) to (53.71, 12.475), **upper and lower rudder split at z 9.22**. Half thickness .27 root, .12 tip. Two small bumps on the leading edge near the band (M).
- **Shelf** between rudder and exhaust: (49.34, 6.64) to (54.89, 6.35), square rear end down to z 4.87, lower edge back up to (52.27, 5.37) over the core cowl. In plan it is .40 thick and tapers to a thin edge from x 52.75 on.
- **Tailplane:** span 21.69; leading edge [y,x] (2.24, 43.98) to (10.65, 50.92), 39.5 deg; trailing edge (1.36, 50.98) to (10.85, 54.13); z .33 to .90 at the root, 2.17 to 2.44 at the tip (10.6 deg up). Elevator line (1.40, 49.07) to (10.85, 53.37), split at y 5.44.

## 5. Engines: three F103-GE-100 (CF6-50C2), 52,500 lb each
- **Wing engines** (D): y 8.18 at the lip, toed in 1.4 deg (the CAD cowl center runs from 8.21 to 8.31 at its rear), lip x 20.60, fan cowl ends 24.90, nozzle 27.60, plug tip 28.05, axis z -2.85, greatest height 2.91, width 2.70, inlet lip circle 2.02. Lip 5.2 m ahead of the wing leading edge at y 8.18. Pylon x 21.8 to 31.5, about .56 wide.
  Look (M): gray cowl, bare lip, gray core cowl, bare metal nozzle ring, brown plug; a strake each side at about 45 deg from the top.
- **Tail engine** (D): lip x 41.72, inlet circle center z 4.82, 2.16 across; outside z 3.30 to 6.12, half width 1.40; cowl ends 52.25; core to 54.88; plug tip (55.38, 4.31). The axis slopes down at the rear. Bare lip about .45 deep. Pylon x 43.2 to 50.3, z 2.4 to 3.2, a thin blade, half width .29 (D).

## 6. Landing gear (D unless said)
- **Nose:** x 8.50, two wheels .64 apart, tires 40x15.5-16 (1.016 x .394), leans aft going up; folds forward (E). Its door carries the last four digits.
- **Wing gears:** x 30.57, y 5.335, four wheels: axles 1.63 apart, wheels 1.37 apart, tires 52x20.5-23 (1.32 x .52). Fold inboard (E). One big gray slab door on the outer side of the leg.
- **Center gear:** x 31.33, y 0, two wheels .95 apart, same tires; folds forward (E). V of two side braces seen from the front.
- In the air just after lift-off the bogies lie level with the body (M, +-3).

## 7. Centerline hose and drogue
Method: ten side-on photos, each solved against 10 to 13 drawing points (1.7 to 3.9 px rms), hose read in the plane y -1.0. One photo has the basket hanging free, nine have a receiver in contact.

**Where it leaves:** x **44.1 +-.25**, y **-1.0 (-0.9 to -1.5)**, z **-1.65 +-.1**. x and y from four photos: rear right in flight 1997 (44.4, -.93, -1.73); parked 2012 (43.8, -.95, -1.91); prototype from below (43.9, -1.5, -1.5); 380th wing from below (43.6, -1.5, -1.5). z from the hose lines of all ten side-on photos carried forward to the mouth (-1.63, scatter .10). The side position is the weakest number.
The mouth is a round tunnel about .55 across in a square panel x 43.65 to 44.70, no door; a short bare-metal collar stands proud of the skin, most at its lower edge (`rear_below_boom_riat2010`). Stowed, a ring of ribs about .35 across shows inside.

**Free trail** (hose_free_trail_f14_f18, 1985, 2.5 px; speed unknown), from the exit [aft, down]: (1.3,.2) (3.6,.7) (8.4,1.75) (13.2,2.8) (17.9,3.6) (21.05,3.9), rim **21.7 aft, 3.9 down** (z -5.6). About 12 deg over most of its length, level at the basket.
Hose out: 21.5 to the coupling, **22.2 +-.6 to the rim**. The press figure of 80 ft (24.4) is probably the whole hose with the turns left on the drum.

**In contact** (basket rim from the exit; "hose" = visible part up to the coupling, starts a little behind the exit):

| photo | aft | down | hose |
|---|---|---|---|
| hose_side_f18_2006 | 16.4 | 2.9 | 15.1 |
| hose_side_f18_2009 | 17.4 | 3.5 | 15.6 |
| hose_side_f18_2008 | 16.0 | 3.1 | 13.5 |
| hose_side_f18_1996 | 16.2 | 3.0 | 13.9 |
| hose_side_f18_2007 | 15.4 | 4.5 | 13.5 |
| hose_side_flickr_navy | 18.3 | 2.6 | 16.3 |
| hose_side_a4m_1982 | 17.7 | 2.3 | 16.3 |
| hose_side_f18_2009b | 16.9 | 4.4 | 14.1 |
| hose_side_f14_1992 | 17.6 | 4.2 | 15.0 |

One line each: 2006 straight, even slope; 2009 straight with a slight sag in the middle; 2008 straight; 1996 bends flatter at the end; 2007 low receiver, hose steepens toward the basket (about 24 deg); Navy 2012 high receiver, almost level at the end; A-4M 1982 highest, flat all along; 2009b low, steepens; 1992 straight and steep.
So: **basket 15.4 to 18.3 aft, 2.3 to 4.5 down**, which is 3.4 to 6.3 pushed in. The hose stays nearly straight: the reel takes up the slack. From the boom window the free hose sags in a gentle curve (hose_boomwin_free_f18d, _f18_2001).

**Marks** (M, repeat in all photos, +-.15): black hose, white bands. Middle of each band, meters ahead of the coupling: .4 and 1.2 (thin), 2.85, 5.95, **9.05 (long)**, 10.6, 12.1, **13.6 (long)**, 15.2, 16.8. Normal band .30, long ones .57 to .62. That is close to 10, 20, 30, 35, 40, 45, 50, 55 ft. Farther up plain black. Some photos show a thin red line along the hose.
**Hose** .085 +-.015 thick (ratio to the basket).
**Basket:** open **.66 +-.06**, coupling front to rim .80 +-.1; about 38 thin bright steel ribs (38 to 40 counted), wire rings between them, short light-gray cloth cells around the rim, slightly wavy.
**Coupling:** white dome .27 across, small dark hole low on one side, ribbed tan-gray sleeve .10 x .25 where the hose enters. The type is not documented.
**Flow** 470 gal/min (P, Air Force); 600 elsewhere. **Speed:** at least 200 kt indicated, sea level to 20,000 ft (P, a public pilot question set). Upper limit not found.
**Signal lamps:** red, amber and green is the NATO convention. None could be seen in any photo; place and size are a GAP.

## 8. Boom, stowed (M)
Pivot (44.35, z -2.25), small fairing x 43.4 to 45.2. Rises 14.5 deg to the rear, about 11.6 long, ends at **x 55.5**, z .62 to 1.08, in an open square box with a black rim. About .45 deep in front, .65 at the box. Outline in `boom.top` and `boom.bottom`.
Fins x 52.35 to 53.3, z .40 to 1.50, **leaning in at the top** by 28 +-8 deg (y +-.82 at the top, +-1.40 at the bottom; `ramp_rear_left_2012`, `ramp_rear_right_2012`), swept front edge, rounded pod where they meet the elevator. Elevator halves rise from z .60 at the boom to .86 at the fins. Outside gray, **inner faces and elevator black**; some elevators carry the wing's name. Colored bands are on the inner tube, hidden when stowed.

## 9. Lights (M unless said)
- **Pilot director lights:** two black slots on the belly, x 15.8 to 22.3 (+-.4), y +-1.0, about .30 wide. Letters not readable.
- **Yellow-orange keel stripe** x 22.3 to 40.4, .22 wide, two white discs just ahead of it (x 21.6, 22.0).
- Strip lights (cream): x 7.65 to 9.45, z .55; x 34.87 to 36.6, z .68; fin (50.98, 9.35) to (49.95, 7.80).
- Lamps: wing root x 21.3; nose side x 6.14, z -1.36; crown beacon 24.4; belly beacon about x 18 (E). Wing-tip lamps standard. Flood lamps for the boom exist (they light receivers at night) but were not located.

## 10. Wing pods (not on this model)
Flight Refuelling Mk 32B on 20 aircraft (P). 87-0119 has them: about 4.7 long, x 35.8 to 40.5 if at y 20 (+-1, E), z about -1.9 parked. Hose 78 ft; extend at 230 kt or more, retract at 280 or less (P).

## 11. Paint: 87-0119, 60th / 349th wing, Travis
Best close view of the same fin scheme: `87-1023_side.jpg` (sister aircraft 87-0123). Chosen because both sides are photographed (`87-0119_a, _b, _c`). Left-side sizes measured on 79-1948, same scheme. The real aircraft carries wing pods; the model does not.
- Gray all over, near sRGB 128/136/142 (E). FS 36173 is the usual AMC gray; no document found that says so for the KC-10. Bare: engine lips, nozzles, wing-tip corners.
- Black, both sides: "U.S. AIR FORCE" x 5.85 to 9.55, z .62 to 1.02; two outline badges x 6.15 and 7.10, z .05, .80 x .85; "60TH AMW" over "349TH AMW" x 2.4 to 3.9, z -1.28 and -1.65; outline star x 38.45, z .67, 1.6 wide. Left only: crew chief box x 5.67 to 6.6, z -.70 to -.42.
- Fin, both sides: **white band z 11.40 to 11.78**, thin black edges, black "TRAVIS", three chevrons in front, brown bear at the rear; flag x 49.6 to 50.85, z 9.44 to 10.07; "AMC" z 8.62 to 8.95; **70119** x 48.75 to 49.85, z 7.83 to 8.15.
- Wings: star on the left upper and right lower side; USAF lower left, upper right (E for upper). Thin red lines across the underside ahead of the ailerons.

## 12. Gaps
- Free trail rests on ONE photo from 1985, basket empty, speed unknown. No hose-length document.
- Signal lamps and flood lamps at the hose station: not seen. Coupling and basket type: not documented. Upper speed limit: not found.
- Hose exit y: photos disagree by .6. Inside of the tunnel: only the rib ring is known.
- Director-light letters, gear bay outlines, center gear doors, wing incidence, twist and sections: not found.
- No close, straight view of the stowed drogue on the ground.
