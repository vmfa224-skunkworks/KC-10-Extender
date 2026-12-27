# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Draws the markings as coverage masks (white = marking) into stages/paint_art/. Own vector shapes: a block letter alphabet in the style of the USAF
technical-order letters (straight strokes, 45 degree corners), star and bar from the official proportions. Small stencils use
DejaVu Sans Bold. Needs PIL. The masks are part of the repository, so this runs only when a marking changes.   python3 -I stages/paint_art.py"""
import os, math
from PIL import Image, ImageDraw, ImageFont, ImageChops
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); OUT = H+'/stages/paint_art/'; os.makedirs(OUT, exist_ok=True); SS = 4
DV = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
T = .175; A = T/2; W = .64; C = .155                                 # stroke, half stroke, letter width, corner cut; unit = letter height
R_, B_, M_ = W-A, 1-A, .5


def offset(P, d, closed=False):
    """polyline P moved d to its left, mitered"""
    n = len(P); out = []
    for i in range(n):
        S = []
        for a, b in ((i-1, i), (i, i+1)):
            if closed or (a >= 0 and b < n): p, q = P[a % n], P[b % n]; l = math.hypot(q[0]-p[0], q[1]-p[1]); S.append((-(q[1]-p[1])/l, (q[0]-p[0])/l))
        if len(S) == 1: m = S[0]; k = d
        else: x, y = S[0][0]+S[1][0], S[0][1]+S[1][1]; l = math.hypot(x, y); m = (x/l, y/l); k = d/max(m[0]*S[0][0]+m[1]*S[0][1], .35)
        out.append((P[i][0]+m[0]*k, P[i][1]+m[1]*k))
    return out


oct_ = lambda x0, x1, z0, z1, c=C: [(x0+c, z0), (x1-c, z0), (x1, z0+c), (x1, z1-c), (x1-c, z1), (x0+c, z1), (x0, z1-c), (x0, z0+c)]
S = lambda *p: ('s', list(p)); O = lambda p: ('o', p); F = lambda *p: ('f', list(p))
AA = [F((0, 0), (W/2-.115, 1), (W/2+.115, 1), (W+.02, 0), (W-.185, 0), (W/2+.01, .80), (W/2-.01, .80), (.165, 0)), S((.16, .27), (W-.14, .27))]
G = {'U': [S((A, 1), (A, A+C), (A+C, A), (R_-C, A), (R_, A+C), (R_, 1))], 'O': [O(oct_(A, R_, A, B_))], '0': [O(oct_(A, R_-.02, A, B_))], 'A': AA, 'I': (T, [S((A, 0), (A, 1))]), '1': (T+.12, [S((A+.12, 0), (A+.12, 1)), F((A+.12, 1), (A, 1), (.0, .86), (.0, .72), (A+.12, .84))]),
     'S': [S((R_, .69), (R_, B_-C), (R_-C, B_), (A+C, B_), (A, B_-C), (A, M_+C), (A+C, M_), (R_-C, M_), (R_, M_-C), (R_, A+C), (R_-C, A), (A+C, A), (A, A+C), (A, .31))],
     'C': [S((R_, .67), (R_, B_-C), (R_-C, B_), (A+C, B_), (A, B_-C), (A, A+C), (A+C, A), (R_-C, A), (R_, A+C), (R_, .33))], 'F': [S((A, 0), (A, B_), (W, B_)), S((A, .50), (W*.86, .50))], 'E': [S((W, A), (A, A), (A, B_), (W, B_)), S((A, .50), (W*.88, .50))],
     'R': [S((A, 0), (A, 1)), S((A, B_), (R_-C, B_), (R_, B_-C), (R_, .46+C), (R_-C, .46), (A, .46)), S((R_-.21, .46), (R_, .20), (R_, 0))], 'D': [O([(A, A), (R_-C, A), (R_, A+C), (R_, B_-C), (R_-C, B_), (A, B_)])],
     'M': (.80, [S((A, 0), (A, 1)), S((.80-A, 0), (.80-A, 1)), F((A, 1), (A+.10, 1), (.40, .52), (.70-A, 1), (.80-A, 1), (.80-A, .80), (.46, .20), (.34, .20), (A, .80))]), 'W': (.86, [F((0, 1), (.17, 1), (.265, .36), (.355, .86), (.505, .86), (.595, .36), (.69, 1), (.86, 1), (.69, 0), (.52, 0), (.43, .50), (.34, 0), (.17, 0))]),
     'T': [S((W/2, 0), (W/2, B_)), S((0, B_), (W, B_))], 'H': [S((A, 0), (A, 1)), S((R_, 0), (R_, 1)), S((A, M_), (R_, M_))], 'V': [F((0, 1), (.185, 1), (W/2, .27), (W-.185, 1), (W, 1), (W/2+.105, 0), (W/2-.105, 0))],
     'L': [S((A, 1), (A, A), (W*.95, A))], 'N': [S((A, 0), (A, 1)), S((R_, 0), (R_, 1)), F((A, 1), (A+.10, 1), (R_, .22), (R_, 0), (R_-.10, 0), (A, .78))], '.': (T, [F((0, 0), (T, 0), (T, T), (0, T))]), ' ': (.30, []), '_': (.04, []), '-': (.4, [S((0, .5), (.4, .5))]),
     '2': [S((A, .69), (A, B_-C), (A+C, B_), (R_-C, B_), (R_, B_-C), (R_, .60), (A, .25), (A, A), (W, A))], '3': [S((A, .72), (A, B_-C), (A+C, B_), (R_-C, B_), (R_, B_-C), (R_, M_+C*.8), (R_-C*.8, M_), (R_, M_-C*.8), (R_, A+C), (R_-C, A), (A+C, A), (A, A+C), (A, .28)), S((.24, M_), (R_-C*.7, M_))],
     '7': [S((0, B_), (R_-.02, B_)), F((W-T-.02, 1), (W, 1), (W, .84), (.36, 0), (.17, 0), (W-T-.02, .84))], '6': [O(oct_(A, R_, A, .56)), S((A, .4), (A, B_-C), (A+C, B_), (R_-C, B_), (R_, B_-C), (R_, .73))],
     '4': [S((W*.72, 0), (W*.72, 1)), F((W*.72, 1), (W*.72-T, 1), (0, .36), (0, .20), (W+.02, .20), (W+.02, .36), (.17, .36), (W*.72-A, .80))], '8': [O(oct_(A+.02, R_-.02, M_, B_, .13)), O(oct_(A, R_, A, M_, .14))], '9': [O(oct_(A, R_, .44, B_)), S((R_, .6), (R_, A+C), (R_-C, A), (A+C, A), (A, A+C), (A, .27))]}


def block(s, h=256, gap=.17):
    """tight mask of a line of block letters"""
    k = h*SS; W_ = [(G[c][0], G[c][1]) if isinstance(G[c], tuple) else (W, G[c]) for c in s]; im = Image.new('L', (int((sum(w for w, _ in W_)+gap*len(s))*k)+8, k)); x = 0.
    for w, sh in W_:
        for kind, P in sh:
            t = Image.new('L', im.size); d = ImageDraw.Draw(t); q = lambda P: [((x+u)*k, (1-v)*k) for u, v in P]
            if kind == 'f': d.polygon(q(P), fill=255)
            elif kind == 'o': a, b = offset(P, A, True), offset(P, -A, True); big = max((a, b), key=lambda p: max(u for u, _ in p)); d.polygon(q(big), fill=255); d.polygon(q(b if big is a else a), fill=0)
            else: d.polygon(q(offset(P, A)+offset(P, -A)[::-1]), fill=255)
            im = ImageChops.lighter(im, t)
        x += w+gap
    return im.crop(im.getbbox())


def plain(s, h=48, track=0.):
    f = ImageFont.truetype(DV, int(h*SS*1.37)); L = s.split('\n'); im = Image.new('L', (int(max(f.getlength(q) for q in L))+40, int(len(L)*h*SS*1.55)+40)); d = ImageDraw.Draw(im)
    for i, q in enumerate(L): d.text((im.width/2, 10+i*h*SS*1.55), q, font=f, fill=255, anchor='ma')
    return im.crop(im.getbbox())


def save(im, name, h): im = im.resize((max(1, round(im.width*h/im.height)), h), Image.LANCZOS); im.save(OUT+name+'.png'); print(name, im.size)


def star(c, r, turn=0): return [(c[0]+q*math.sin(math.radians(36*i+turn)), c[1]-q*math.cos(math.radians(36*i+turn))) for i in range(10) for q in ((r, r*.381966)[i % 2],)]


def insignia(R=300):
    """low-visibility star and bar, outlines only: circle radius 1, bars as long as the radius less the part behind the circle"""
    r = R*SS; lw = .10*r; im = Image.new('L', (int(3.92*r), int(2.04*r))); d = ImageDraw.Draw(im); cx, cy = im.width/2, im.height/2; bx, bh = 1.90*r, .34*r
    for a, b, f in ((0, 0, 255), (lw, lw, 0)): d.rectangle([cx-bx+a, cy-bh-.05*r+b, cx+bx-a, cy+bh-.05*r-b], fill=f)
    for sx in (-1, 1):                                               # inner stripe of each bar
        x0, x1 = sorted((cx+sx*1.08*r, cx+sx*(bx-2.1*lw)))
        for a, f in ((0, 255), (lw*.8, 0)): d.rectangle([x0+a, cy-.05*r-.155*r+a, x1-a, cy-.05*r+.155*r-a], fill=f)
    d.ellipse([cx-r, cy-r, cx+r, cy+r], fill=255); d.ellipse([cx-r+lw, cy-r+lw, cx+r-lw, cy+r-lw], fill=0)
    d.polygon(star((cx, cy), r-lw*.6), fill=255); d.polygon(star((cx, cy), r*.70), fill=0); return im


def italic(im, deg=14):
    """slanted letters of the fin band"""
    k = math.tan(math.radians(deg)); w = im.width+int(k*im.height)+2; return im.transform((w, im.height), Image.AFFINE, (1, k, -k*im.height, 0, 1, 0), Image.BICUBIC)


def wing_name(num, th='TH', h=256):
    """60TH AMW: number, small raised TH, AMW"""
    a, b, c = block(num, h, .15), block(th, round(h*.46), .15), block('AMW', h, .15); g = round(.17*h*SS); im = Image.new('L', (a.width+b.width+c.width+round(2.9*g), h*SS)); im.paste(a, (0, 0)); im.paste(b, (a.width+g, 0)); im.paste(c, (a.width+b.width+round(2.9*g), 0)); return im


def shield(kind, h=256):
    """outline badge: own simplified drawing in the layout of the two command shields. kind amc: globe between two wings; afr: star over a globe segment"""
    k = h*SS; w = int(.95*k); im = Image.new('L', (w, k)); d = ImageDraw.Draw(im); lw = int(.034*k)
    def sh(m): return [(m, m*1.0), (w*.25, .055*k+m), (w/2, m*.9), (w*.75, .055*k+m), (w-m, m), (w-m, .52*k)]+[(w/2+(w/2-m)*math.cos(t), .52*k+(.48*k-m)*math.sin(t)**1.0) for t in (math.pi*i/40 for i in range(1, 40))]+[(m, .52*k)]
    d.polygon(sh(2), fill=255); d.polygon(sh(lw), fill=0); y = .80*k; d.line([(w*.13, y), (w*.87, y)], fill=255, width=lw); cx, cy, r = w/2, .43*k, .19*k
    if kind == 'amc':
        d.ellipse([cx-r, cy-r, cx+r, cy+r], outline=255, width=lw); d.line([(cx-r, cy), (cx+r, cy)], fill=255, width=lw//2); d.line([(cx, cy-r), (cx, cy+r)], fill=255, width=lw//2); d.ellipse([cx-r*.5, cy-r, cx+r*.5, cy+r], outline=255, width=lw//2)
        for s_ in (-1, 1):
            for i in range(4): a = cx+s_*(r*1.08+i*.01*k); d.polygon([(a, cy+(.13-.075*i)*k), (a, cy+(.075-.075*i)*k), (cx+s_*w*(.43-.035*(3-i)), cy+(-.02-.075*i)*k)], fill=255)
    else:
        d.polygon(star((cx, cy-.05*k), .20*k), fill=255); d.polygon(star((cx, cy-.05*k), .125*k), fill=0); d.arc([cx-.36*k, cy+.12*k, cx+.36*k, cy+.62*k], 200, 340, fill=255, width=lw); d.arc([cx-.30*k, cy+.18*k, cx+.30*k, cy+.62*k], 205, 335, fill=255, width=lw//2)
    for i in range(5): x = w*(.33+.085*i); d.rectangle([x, .845*k, x+.055*k, .885*k], fill=255)      # the motto line, not readable at this size
    return im


def bear(h=160):
    """walking bear, head to the LEFT; own drawing"""
    P = [(.02, .60), (.05, .68), (.12, .73), (.15, .80), (.19, .74), (.27, .77), (.36, .90), (.50, .93), (.66, .88), (.82, .90), (.93, .80), (.97, .62), (.96, .40), (1.0, .10), (.99, .0), (.88, .0), (.87, .08), (.82, .32), (.76, .14), (.78, .0), (.66, .0), (.65, .1), (.66, .38), (.54, .40), (.42, .36), (.41, .1), (.43, .0), (.31, .0), (.30, .1), (.29, .32), (.22, .10), (.24, .0), (.12, .0), (.11, .09), (.17, .40), (.17, .52), (.10, .54)]
    k = h*SS; im = Image.new('L', (int(1.62*k)+4, k+4)); ImageDraw.Draw(im).polygon([(2+x*1.62*k, 2+(1-z)*k) for x, z in P], fill=255); return im


for name, s, h, g in (('usaf_side', 'U.S._AIR FORCE', 200, .17), ('usaf_wing', 'USAF', 400, .17), ('serial', '70119', 200, .20), ('no0119', '0119', 128, .20), ('crown', '870119', 128, .20), ('amc', 'AMC', 200, .17), ('pdlF', 'F', 96, .2), ('pdlA', 'A', 96, .2), ('pdlU', 'U', 96, .2), ('pdlD', 'D', 96, .2)): save(block(s, gap=g), name, h)
save(italic(block('TRAVIS', gap=.16)), 'travis', 200); save(wing_name('60'), 'w60', 128); save(wing_name('349'), 'w349', 128)
save(insignia(), 'star', 400); save(shield('amc'), 'badge_amc', 256); save(shield('afr'), 'badge_afr', 256); save(bear(), 'bear', 128)
for name, s, h in (('nostep', 'NO STEP', 48), ('chief', 'CREW CHIEF', 64), ('second', 'SECONDARY ENTRANCE\nTRY FORWARD DOOR FIRST', 80), ('warn_eng', 'WARNING\nSTAY CLEAR OF INLET\nAND EXHAUST', 96), ('rescue', 'RESCUE', 48),
                   ('data', 'U.S. AIR FORCE KC-10A\nA.F. SERIAL NO. 87-0119', 80), ('hatch', 'EXIT RELEASE\nPUSH', 80)): save(plain(s), name, h)
