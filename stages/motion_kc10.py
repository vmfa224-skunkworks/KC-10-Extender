# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""What turns on the KC-10, for stages/add_motion.py (--spec) and for every check that wants the values. All places come from the numbers the engines were built with (parts/part_engines.py, layout.py).
Only the two wing engines: the tail engine has no fan modeled (a dark disc 2 m down the intake), nothing to turn there.
TURNS: the game runs value 41 from 0 to 1 in exactly 5 s, airborne with the gear up, and holds it still on the ground and with the gear down.
  38 equal blades: 9.47 degrees apart. The eye joins each blade to the nearest one in the next picture, so a step of half a spacing (4.74 degrees) or more looks still, flickers or runs backwards.
  step = 72 * turns / pictures per second.   turns 3: 3.6 degrees at 60 (0.38 of a spacing), 3.0 at 72 (0.32), 2.4 at 90 (0.25): forward at every rate.   turns 4: 0.51 at 60, too much.
  So 3 (0.6 turns a second) is the fastest that never strobes from 60 up. Under 48 pictures a second it starts to flicker.
SECOND LINK: 370 / 371, one turn over 0..1, inside the 41 node: the engine rotation DCS gives some aircraft types from engine start. This type does not get it: it stays 0 and changes nothing.
  Order = the engines in the entry: left, right (370, 371); the tail engine would be 372."""
import os, sys, math
_R = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [p for p in (_R, os.path.join(_R, 'tools')) if p not in sys.path]
TURNS, ARG, ARG2 = 3, 41, (370, 371)
ARGS = {ARG, *ARG2}; NAME = 'kc10_engines_%d_rotor'; SPACING = 360/38


def spec():
    import layout as L
    # read from the part file as text: importing it pulls in the whole modeling library
    import re; t = open(os.path.join(_R, 'parts', 'part_engines.py')).read(); fs, fr = map(float, re.search(r'^FAN_S, FAN_R, SPIN_R = ([\d.]+), ([\d.]+),', t, re.M).groups()); nb = int(re.search(r'^BLADES = (\d+)', t, re.M)[1])
    out = []
    for e, a2 in zip(L.ENGINES, ARG2):
        toe = math.tan(math.radians(e['toe_in_deg'])); x, y, z = e['lip']; s = e['side']
        out.append(dict(name=NAME % e['number'], source='kc10_engines_%d_fan_dark' % e['number'], mode='split',
                        hub=(x-fs, s*(abs(y)+fs*toe), z), axis=(1, -s*toe, 0),                                   # part_engines.F(): the axis runs outboard going aft
                        window=(-.60, .60, 1.15), pieces=nb+1, tris=nb*12+384, blades=nb, sense=1,                # 38 blades and the spinner with its backing disc; CF6: clockwise seen from behind
                        turns=TURNS, arg=ARG, turns2=1, arg2=a2, casing=['kc10_engines_%d_cowl' % e['number']], gap=.004, rim=(-.33, 1.12, 24)))
    return out
