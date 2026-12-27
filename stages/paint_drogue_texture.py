# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""kc10_drogue.png: texture of the hose, sleeve, coupling and basket (material `Drogue`, stages/add_hose.py).   python3 -B stages/paint_drogue_texture.py OUT.png [size=2048]
(numpy + PIL.) UV blocks (v up): hose u 0-.25, one turn = hose_geom.HOSE_U (v = 1 - meters from the hub / 26) | coupling u .27-.48 (v per hose_geom.COUPLING) | dark caps
(.62, .02) | sleeve u .52-.73, v .30-.86 | basket u .77-.98: cloth band outside v .005-.065, inside .07-.13, tabs .14-.18 (u .775-.795), cord .185-.225, steel ribs and wires .27-.47.
Look: basket_face_f18e, basket_close_f18_2008, basket_close_f18f_2009: black hose with ten white bands and a thin red line low on one side, tan-gray ribbed sleeve, dark blue ring, white dome with
chipped paint at its rear edge and one small dark hole low on one side, bright steel ribs, dirty white cloth."""
import os, sys
sys.dont_write_bytecode = True; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import hose_geom as G
from PIL import Image
N = int(sys.argv[2]) if len(sys.argv) > 2 else 2048; S = N; K = N / 1024; rng = np.random.default_rng(10); img = np.zeros((S, S, 3), np.float32) + (70, 71, 72)

def box(u0, v0, u1, v1): return slice(round((1 - v1) * S), round((1 - v0) * S)), slice(round(u0 * S), round(u1 * S))
def grid(u0, v0, u1, v1): r = box(u0, v0, u1, v1); h, w = img[r].shape[:2]; return r, *np.meshgrid((np.arange(w) + .5) / w * (u1 - u0) + u0, v1 - (np.arange(h) + .5) / h * (v1 - v0))
def noise(sh, k, a): k = max(1, round(k * K)); h, w = sh; n = rng.normal(0, 1, (h // k + 2, w // k + 2)).astype(np.float32); return np.array(Image.fromarray(n).resize((w, h), Image.BICUBIC)) * a
def put(r, g, tint=(1, 1, 1)): img[r] = g[..., None] * np.array(tint, np.float32)
def fill(u0, v0, u1, v1, c): img[box(u0, v0, u1, v1)] = c

# hose: angle = (u - HOSE_U[0]) / HOSE_U[1] turns from +y (left) over +z (up); .625 = low on the right
r, U, V = grid(0, 0, .25, 1); g = 27 + noise(U.shape, 8, 2) + noise(U.shape, 90, 3); put(r, g, (1.03, 1, .98)); M = (1 - V) * G.VLEN; a = ((U - G.HOSE_U[0]) / G.HOSE_U[1]) % 1
red = (np.abs(a - .625) < .024) & (noise(U.shape, 6, 1) > -1.3); img[r] = np.where(red[..., None], np.array((104, 30, 25)) + noise(U.shape, 6, 8)[..., None], img[r])
for p, q in G.BANDS: w = np.clip(np.minimum(M - p, q - M) / .012 + .5, 0, 1)[..., None]; img[r] = img[r] * (1 - w) + w * (np.array((205, 201, 188)) + noise(U.shape, 5, 5)[..., None] + noise(U.shape, 40, 7)[..., None])
# coupling along its profile: socket ring, blue ring, white dome, mouth
r, U, V = grid(.25, 0, .50, 1); g = np.select([V < .07, V < .135, V < .76, V < .83], [150, 40, 222, 120], 28.) + noise(U.shape, 10, 2) + noise(U.shape, 80, 4); put(r, g, (1, 1, .975)); ring = (V > .07) & (V < .135); img[r] = np.where(ring[..., None], np.array((38, 46, 92)) + noise(U.shape, 8, 4)[..., None], img[r])
chip = ((V > .50) & (V < .76) & (noise(U.shape, 7, 1) > 2.35 - 2.6 * np.clip((V - .56) / .18, 0, 1))) | (np.abs(V - .555) < .003); img[r] = np.where(chip[..., None], np.array((112, 108, 100)) + noise(U.shape, 5, 6)[..., None], img[r])
a = (U - .27) / .21; hole = ((a - .70) / .034) ** 2 + ((V - .30) / .060) ** 2; img[r] = np.where((hole < 1)[..., None], 16., np.where((hole < 1.5)[..., None], 150., img[r]))
# caps; sleeve: tan-gray wound rings
fill(.50, 0, .75, 1, (22, 22, 23)); r, U, V = grid(.50, .28, .75, .845); t = ((V - .30) / .55 * 26 + (U - .52) / .21) % 1; put(r, 92 + 46 * np.sin(np.pi * t) ** 2 + noise(U.shape, 12, 4) + noise(U.shape, 60, 7), (1.03, 1, .90)); fill(.50, .845, .75, .90, (58, 57, 54))
# basket: cloth, one cell per rib spacing; cord; steel
fill(.75, 0, 1, 1, (120, 119, 114)); r, U, V = grid(.76, 0, .99, .135); t = ((U - .77) / .21 * G.RIBS + .5) % 1; g = 208 + noise(U.shape, 6, 7) + noise(U.shape, 40, 10); g -= 46 * (V > .0675) + 60 * np.clip((.10 - np.abs(t - .0)) / .10, 0, 1) + 60 * np.clip((.10 - np.abs(t - 1)) / .10, 0, 1)
vv = np.where(V > .0675, (V - .07) / .06, 1 - (V - .005) / .06); g -= 42 * (np.abs(t - .5) < .5 * np.clip(vv, 0, 1) * .7); put(r, g, (1, .985, .93))
r, U, V = grid(.76, .135, .99, .183); put(r, 214 + noise(U.shape, 5, 8), (1, .985, .93)); r, U, V = grid(.76, .183, .99, .235); t = ((U - .77) / .21 * G.RIBS * 3) % 1; put(r, 158 + 34 * np.sin(np.pi * t) + noise(U.shape, 5, 8), (1, .98, .92))
r, U, V = grid(.76, .26, .99, .48); put(r, np.where(U < .865, 124, 178) + noise(U.shape, 14, 8) + noise(U.shape, 70, 9), (1, .99, .96))      # ribs: outside darker, inside bright
im = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)); os.makedirs(os.path.dirname(os.path.abspath(sys.argv[1])), exist_ok=True); im.save(sys.argv[1]); print('DROGUE TEXTURE', sys.argv[1], im.size)
