#!/usr/bin/env python3
# VMFA-224 Skunkworks, coffeeware: see LICENSE
"""Boeing DC-10-30/40 airport-planning CAD (ref/docs/dwg/dc1030/dc10-30a.dxf, drawn in FEET) -> ref/ortho_vectors.json.
Run: python3 -I tools/ref_kc10_cad.py    Output in meters: x aft of the nose tip, y left, z above the center of the body circle (radius 3.010).
views: side [x,z], top [x,y], front [y,z]; each a list of chains [[a,b],...], longest first. Plain airliner art, nothing added."""
import json,math,os
from collections import defaultdict
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));FT=.3048
def load(fn):
    L=[s.rstrip('\r\n') for s in open(fn,encoding='latin-1')];e=[];cur=None;sec=None
    P=[(int(L[i]),L[i+1].strip()) for i in range(0,len(L)-1,2)]
    for i,(c,v) in enumerate(P):
        if c==2 and P[i-1]==(0,'SECTION'): sec=v
        if c==0:
            cur=dict(t=v,g=[]) if sec=='ENTITIES' else None
            if cur: e.append(cur)
        elif cur is not None: cur['g'].append((c,v))
    return e
def polys(fn):
    out=[];cur=None;closed=0;f=lambda x,k:float(dict(x['g']).get(k,0))
    for x in load(fn):
        t=x['t']
        if t=='POLYLINE': cur=[];closed=int(f(x,70))&1
        elif t=='VERTEX' and cur is not None:
            if not int(f(x,70))&16: cur.append((f(x,10),f(x,20)))
        elif t=='SEQEND':
            if closed and cur: cur.append(cur[0])
            if cur: out.append(cur)
            cur=None
        elif t=='LINE': out.append([(f(x,10),f(x,20)),(f(x,11),f(x,21))])
        elif t in('ARC','CIRCLE'):
            r=f(x,40);a,b=(f(x,50),f(x,51)) if t=='ARC' else (0,360);b+=360*(b<a);n=max(3,int((b-a)/6)+2)
            out.append([(f(x,10)+r*math.cos(math.radians(a+(b-a)*i/(n-1))),f(x,20)+r*math.sin(math.radians(a+(b-a)*i/(n-1)))) for i in range(n)])
    return out
def chain(S,tol=3):
    """join pieces that share an endpoint used by exactly two pieces; stop at sharp corners' branches only"""
    k=lambda p:(round(p[0],tol),round(p[1],tol));E=defaultdict(list);S=[s for s in S if len(s)>1]
    seen=set();U=[]
    for s in S:
        q=(tuple(sorted((k(s[0]),k(s[-1])))),len(s))
        if len(s)==2 and q in seen: continue
        seen.add(q);U.append(s)
    for i,s in enumerate(U):
        for e in (0,-1): E[k(s[e])].append(i)
    used=set();out=[]
    def grow(c):
        while True:
            c_=[i for i in E[k(c[-1])] if i not in used]
            if len(E[k(c[-1])])!=2 or not c_: return c
            s=U[c_[0]];used.add(c_[0]);c=c+(s[1:] if k(s[0])==k(c[-1]) else s[::-1][1:])
    for i,s in enumerate(U):
        if i in used: continue
        used.add(i);c=grow(list(s));out.append(grow(c[::-1]))
    L=lambda c:sum(math.dist(a,b) for a,b in zip(c,c[1:]))
    return sorted(out,key=L,reverse=True)
NOSE=2070.99
if __name__=='__main__':
    P=polys(H+'/ref/docs/dwg/dc1030/dc10-30a.dxf')
    box=lambda a,b,c,d:[s for s in P if all(a<=q[0]<=b and c<=q[1]<=d for q in s)]
    side=box(2070.9,2253,2456,2516);top=box(2070.9,2253,2515.0,2681);front=box(1866,2032,2456,2516)
    crown=max(q[1] for s in side for q in s if q[0]<2120);zc=crown-9.875          # printed radius 118.5 in
    yc=(min(q[1] for s in top for q in s)+max(q[1] for s in top for q in s))/2;xc=(min(q[0] for s in front for q in s if q[1]>2460)+max(q[0] for s in front for q in s if q[1]>2460))/2
    body=max((s for s in chain(front) if abs(s[0][0]-s[-1][0])<.2 and 19<max(q[0] for q in s)-min(q[0] for q in s)<20.5),key=len)
    fz=(max(q[1] for q in body)+min(q[1] for q in body))/2-zc     # the front view is set by its own body circle (its fin tip then sits 0.15 m lower than in the side view)
    g=lambda V,f:[[[round(c,3) for c in f(q)] for q in s] for s in chain(V) if sum(math.dist(a,b) for a,b in zip(s,s[1:]))>.05]   # shorter = dashes of hidden lines (doors on the far side, wheels under the wing)
    o=dict(source='Boeing DC-10-30/40 CAD 3-view (boeing.com airport planning), feet * 0.3048; z=0 is the center of the body circle',
      side=g(side,lambda q:((q[0]-NOSE)*FT,(q[1]-zc)*FT)),top=g(top,lambda q:((q[0]-NOSE)*FT,-(q[1]-yc)*FT)),front=g(front,lambda q:((q[0]-xc)*FT,(q[1]-fz-zc)*FT)))
    json.dump(o,open(H+'/ref/ortho_vectors.json','w'),separators=(',',':'))
    print({k:len(o[k]) for k in('side','top','front')},'zc',zc,'yc',yc,'xc',xc,'fz',fz)
