#!/usr/bin/env python3
# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""ref/img/ortho_{side,top,front}.png + *_sil.png, 40 px/m, from ref/ortho_vectors.json (DC-10-30 CAD) + tanker parts from ref/dims.json.
Run: <python with pillow, numpy, opencv> -I tools/ref_kc10_ortho.py"""
import json,os,math
import cv2,numpy as np
from PIL import Image,ImageDraw
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));I=H+'/ref/img/';os.makedirs(I,exist_ok=True);A=json.load(open(H+'/ref/ortho_vectors.json'));D=json.load(open(H+'/ref/dims.json'))
def R(p):
    o=D
    for k in p.split('.'):o=o[k]
    return o['v'] if isinstance(o,dict) and 'v' in o else o
S=40;Q=4;K=(60,60,60);G=(205,205,205);T=(170,185,200)
def make(name,size,ox,oy,sy,segs,adds,base=()):
    W,Hh=size;f=lambda p:((ox+S*p[0])*Q,(oy+sy*S*p[1])*Q);im=Image.new('RGB',(W*Q,Hh*Q),'white');d=ImageDraw.Draw(im)
    for s in segs: d.line([f(p) for p in s],fill=K,width=6)
    for b in base: d.polygon([f(p) for p in b],fill=K)
    a=(np.asarray(im.convert('L'))<128).astype('uint8');h,w=a.shape;m=np.zeros((h+2,w+2),'uint8');m[1:-1,1:-1]=a
    cv2.floodFill(np.zeros((h,w),'uint8'),m,(0,0),0,flags=4|cv2.FLOODFILL_MASK_ONLY|(2<<8));out=Image.fromarray(((m[1:-1,1:-1]==2)*255).astype('uint8'))
    im=Image.new('RGB',im.size,G);d=ImageDraw.Draw(im)
    for s in segs: d.line([f(p) for p in s],fill=K,width=6,joint='curve')
    im.paste((255,255,255),mask=out);sil=out.copy();d=ImageDraw.Draw(im);e=ImageDraw.Draw(sil)
    for kind,pts in adds:
        q=[f(p) for p in pts]
        if kind=='poly': d.polygon(q,fill=T);d.line(q+q[:1],fill=K,width=6);e.polygon(q,fill=0)
        elif kind=='line': d.line(q,fill=K,width=6)
        elif kind=='white': d.polygon(q,fill='white');e.polygon(q,fill=255)
    im.resize(size,Image.LANCZOS).save(I+'ortho_%s.png'%name);sil.resize(size,Image.LANCZOS).point(lambda v:0 if v<128 else 255).save(I+'ortho_%s_sil.png'%name)
    b=Image.eval(sil,lambda v:255-v).getbbox();print(name,size,'extent',[round((b[i]/Q-(ox if i%2==0 else oy))/S*(1 if i%2==0 else sy),2) for i in range(4)])
box=lambda a,b,c,d:[(a,b),(c,b),(c,d),(a,d),(a,b)]
ell=lambda cx,cy,rx,ry:[(cx+rx*math.cos(t*math.pi/30),cy+ry*math.sin(t*math.pi/30)) for t in range(61)]
def cabin(s):
    x=[p[0] for p in s];z=[p[1] for p in s];return max(x)-min(x)<.4 and min(z)>=.2 and max(z)<=.9 and 6<min(x)<41
def gear(s):
    x=[p[0] for p in s];z=[p[1] for p in s];return max(z)<-2.9 and min(z)<-3.9 and (max(x)<10 or min(x)>29) or (9.1<min(x) and max(x)<9.3)
# side
segs=[s for i,s in enumerate(A['side']) if i not in (6,21,22,32,40) and not cabin(s) and not gear(s)];op=R('fuselage.boom_operator_station');fi=R('boom.fins');el=R('boom.elevator');pf=R('boom.pivot_fairing')
tt=[(p['x'],p['z_top']) for p in R('fuselage.tail_profile') if p['x']>=49.5]+[(51.99,1.17)];segs.append(tt)
adds=[('poly',R('boom.bottom')+R('boom.top')[::-1]),('poly',[(pf['x'][0],-2.12),(44.35,pf['z_bottom']),(45.4,-2.05),(45.4,-1.70),(44.6,-1.80)]),
 ('poly',[(el['x'][0],el['z']-.06),(el['x'][1],el['z']-.06),(el['x'][1],el['z']+.06),(el['x'][0],el['z']+.06)]),
 ('poly',[(fi['x_bottom'][0],fi['z'][0]),(fi['x_bottom'][1]-.2,fi['z'][0]),(fi['x_bottom'][1],.85),(fi['x_top'][1],fi['z'][1]),(fi['x_top'][0],fi['z'][1])]),
 ('poly',[(op['x'][0],-2.93),(39.4,-3.0),(40.4,op['z_bottom']),(41.3,-2.93),(op['x'][1],-2.80),(op['x'][1],-2.58),(38.8,-2.92)]),('line',box(op['side_window_x'][0],op['side_window_z'][0],op['side_window_x'][1],op['side_window_z'][1]))]
q=R('fuselage.doors.main_cargo_L');adds.append(('line',box(q['x'][0],q['z'][0],q['x'][1],q['z'][1])))
for w in R('fuselage.windows'): adds.append(('line',ell(w['x'],w['z'],w['w']/2,w['h']/2)))
x=R('hose.exit');adds.append(('line',ell(x['x'],x['z'],.15,.27)))
for gx,gr,gz in ((8.5,.508,R('nose_gear.axle_z')),*((v,.66,R('main_gear.axle_z')) for v in R('main_gear.axles_x'))): adds.append(('poly',[(a,max(b,R('overall.ground_z_at_nose_gear' if gx<9 else 'overall.ground_z_at_main_gear'))) for a,b in ell(gx,gz,gr,gr)]))
adds+=[('poly',[(31.2,-4.6),(31.46,-4.6),(31.5,-2.95),(31.16,-2.95)]),('poly',[(29.75,-4.68),(31.38,-4.68),(31.38,-4.52),(29.75,-4.52)]),('poly',[(30.35,-4.5),(30.78,-4.5),(30.95,-2.95),(30.2,-2.95)]),('poly',[(8.42,-4.75),(8.58,-4.75),(8.9,-2.95),(8.72,-2.95)])]
make('side',(2400,800),80,540,-1,segs,adds)
# top (left wing at the bottom)
W=R('fuselage.nose_profile')+R('fuselage.tail_profile');body=[(p['x'],p['half_width']) for p in W]+[(p['x'],-p['half_width']) for p in W[::-1]]
wd=[(52.9,.27),(55.5,.23)];adds=[('poly',[(54.95,-.23),(55.5,-.23),(55.5,.23),(54.95,.23)])]
for sg in (1,-1): adds+=[('poly',[(fi['x_bottom'][0],sg*fi['y_top']),(fi['x_bottom'][1],sg*fi['y_top']),(fi['x_bottom'][1],sg*fi['y_bottom']),(fi['x_bottom'][0],sg*fi['y_bottom'])])]
def stray(s):
    x=[p[0] for p in s];y=[p[1] for p in s];return (min(x)>8 and max(x)<10) or min(y)>25.17
make('top',(2400,2080),80,1040,1,[s for s in A['top'] if not stray(s)],adds,[body])
# front (aircraft left wing at image right)
segs=[s for i,s in enumerate(A['front']) if i not in (1,2,31)];adds=[]
for sg in (1,-1):
    adds+=[('poly',box(sg*4.35,-5.22,sg*4.87,-3.90)[:4]),('poly',box(sg*5.72,-5.22,sg*6.24,-3.90)[:4]),('poly',box(sg*.215,-5.22,sg*.735,-3.90)[:4]),('line',[(sg*4.87,-4.6),(sg*5.72,-4.6)]),('poly',box(sg*5.18,-4.6,sg*5.46,-1.9)[:4])]
adds+=[('poly',box(-.1,-4.6,.1,-3.0)[:4]),('line',[(-.9,-2.95),(0,-4.0),(.9,-2.95)])]
adds.append(('poly',[(-.75,-2.93),(-.55,-3.02),(.55,-3.02),(.75,-2.93)]))
make('front',(2080,800),1040,540,-1,segs,adds)
