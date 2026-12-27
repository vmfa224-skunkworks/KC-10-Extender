# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Picture set of the boom type's own parts (telescoping tube, lit director lamps):  python3 stages/paint_boom_texture.py [--out DIR]      needs numpy + PIL
Writes kc10a_boom.png (2048 x 512), kc10a_boom_nm.png, kc10a_boom_roughmet.png.
Layout: u = s / LEN, s = meters forward of the nozzle's end. Rows 0 .. 383 = once round the tube, starting on top, toward the LEFT; rows 400 .. 511 = lamp swatches (SW: u, v of their middles).
Colors by eye from boom_nozzle_close.jpg, rear_below_boom_riat2010.jpg, side_left_f22_boom.jpg, boom_tail_open_travis.jpg. Seen: red ring, white bulb, tan cylinder, cream collar, olive with gray rails to
s 2.3, red to 3.05, orange with yellow chevrons to about 4.4, a little green at the mouth in the Travis photo. GUESSED: everything forward of 4.4 (green, then orange and red again = far limit)."""
import os, sys
LEN = 7.40; W, H, TURN = 2048, 512, 384; SW = dict(red=(.10, .11), amber=(.30, .11), green=(.50, .11), gray=(.70, .11))      # v from below
ZONES = ((0, (150, 150, 150)), (.40, (226, 226, 220)), (.53, (196, 58, 34)), (.59, (226, 226, 220)), (.90, (52, 50, 46)), (.95, (128, 119, 88)), (1.20, (192, 187, 164)), (1.36, (112, 108, 64)), (2.30, (206, 46, 34)),
         (3.05, (228, 112, 26)), (4.40, (74, 122, 62)), (5.35, (228, 112, 26)), (5.90, (206, 46, 34)))
CHEVRON = ((3.05, 4.40, (236, 196, 60)), (5.35, 5.90, (236, 196, 60)))
RAIL = (60, 60, 58)
def main():
    import numpy as np; from PIL import Image
    out = sys.argv[sys.argv.index('--out')+1] if '--out' in sys.argv else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'out/boom/tex'); os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(10); s = (np.arange(W)+.5)/W*LEN; a = (np.arange(TURN)+.5)/TURN*360; S, P = np.meshgrid(s, a); C = np.zeros((H, W, 3)); T = C[:TURN]; rough = np.full((H, W), .55); metal = np.zeros((H, W))
    for x, c in ZONES: T[S >= x] = c
    for x0, x1, c in CHEVRON:                                              # slanted dashes, mirrored about the side line
        q = (S-x0+np.abs((P % 180)-90)/90*.12) % .30; T[(S >= x0) & (S < x1) & (q < .10)] = c
    rail = (S > 1.36) & (np.abs(((P) % 60)-30) < 7.5); T[rail] = RAIL; edge = (S > 1.36) & (np.abs(np.abs((P % 60)-30)-8.2) < .8); T[edge] *= .55
    for x, _ in ZONES[1:8]: T[np.abs(S-x) < .005] *= .45                   # joints of the end pieces
    for x in (1.225, 1.335): T[(np.abs(S-x) < .007) & (np.abs(P % 15-7.5) < 1.6)] *= .5      # rivets of the collar
    T[(S > .90) & (S < .95) & (P % 6 < 3)] = (96, 92, 84)                   # spring
    n = np.repeat(np.repeat(rng.random((TURN//8, W//32)), 8, 0), 32, 1); k = np.ones(25)/25; n = np.apply_along_axis(lambda v: np.convolve(v, k, 'same'), 1, n); T *= (.90+.16*n)[..., None]; T *= (1-.10*np.clip(-np.cos(np.radians(P)), 0, 1))[..., None]      # grime, a little darker below
    for n_, c in dict(red=(255, 40, 40), amber=(255, 176, 40), green=(70, 255, 110)).items(): u = int(SW[n_][0]*W); C[400:, u-200:u+200] = c      # the lit colors
    C[400:, 1240:1640] = (96, 103, 109)      # the skin's gray around the boom's root: the fixed yoke
    Image.fromarray(np.clip(C, 0, 255).astype('uint8')).save(out+'/kc10a_boom.png')
    rough[:TURN][rail] = .38; metal[:TURN][rail] = .5
    Image.fromarray(np.stack([np.full((H, W), 255.), rough*255, metal*255], 2).astype('uint8')).save(out+'/kc10a_boom_roughmet.png'); Image.fromarray(np.full((64, 64, 3), (128, 128, 255), 'uint8')).save(out+'/kc10a_boom_nm.png'); print('BOOM TEXTURE', out)
if __name__ == '__main__': main()
