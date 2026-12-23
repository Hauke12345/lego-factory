import numpy as np, itertools, collections, sys
from robenum import robot
BM={'41239':13,'40490':9,'32524':7,'32278':15}
def holes(p):
    n=p['part']; H=[]
    if n in BM: H=[((0,0,20*(i-(BM[n]-1)/2)),(0,1,0),10,'R') for i in range(BM[n])]
    if n=='32065': H=[((0,0,20*(i-3)),(0,1,0),5,'R') for i in range(7)]
    if n=='32140': H=[((0,0,0),(0,1,0),10,'A')]+[((0,0,z),(0,1,0),10,'R') for z in (20,40,60)]+[((20,0,60),(0,1,0),10,'R')]
    if n in('3702','3700'): k=7 if n=='3702' else 1; H=[((20*(i-(k-1)/2),10,0),(0,0,1),10,'R') for i in range(k)]
    if n=='3648b': H=[((0,0,0),(0,0,1),10,'A')]
    if n=='6536': H=[((0,0,0),(1,0,0),10,'A'),((0,20,0),(0,0,1),10,'R')]
    if n=='26910': H=[((sx*50,0,z),(1,0,0),10,'R') for sx in(-1,1) for z in(-140,-120,-100,-20)]+[((sx*50,66,140),(1,0,0),10,'A') for sx in(-1,1)]
    return [(p['M']@np.r_[a,1])[:3].tolist()+[(p['M'][:3,:3]@np.array(b,float)),t,k] for a,b,t,k in H]
ROD={'2780':(40,'P'),'6558':(60,'P'),'3749':(40,'AP'),'3705':(80,'A'),'3706':(120,'A'),'44294':(140,'A'),'4519':(60,'A')}
BOX={'3460':(8,1,8),'3034':(8,2,8),'3035':(8,4,8),'3001':(4,2,24),'3004':(2,1,24),'3020':(4,2,8),'3702':(8,1,24),'3700':(2,1,24),'3008':(8,1,24),'26913':(4,6,72),'26912':(4,2,48)}
def box(p):
    x,z,h=BOX[p['part']]; c=np.array([[a*x*10,b,c*z*10,1] for a in(-1,1) for b in(0,h) for c in(-1,1)],float)
    w=(p['M']@c.T).T[:,:3]; return w.min(0),w.max(0)
def conns(Q):
    C=[]
    rods=[q for q in Q if q['part'] in ROD]; hh=[(q,h) for q in Q for h in holes(q)]
    for r in rods:
        L,k=ROD[r['part']]; c=r['M'][:3,3]; u=r['M'][:3,0]
        for q,h in hh:
            v=np.array(h[:3])-c; s=v@u
            if abs(abs(u@h[3])-1)>1e-3 or np.linalg.norm(v-s*u)>1: continue
            ov=min(L/2,s+h[4])-max(-L/2,s-h[4])
            if ov>3:
                C.append((r['name'],q['name'],'axle-fixed' if h[5]=='A' else ('axle in ROUND hole' if k=='A' else 'pin'),round(float(ov))))
    B=[(q,)+box(q)+(q['M'][:3,1],) for q in Q if q['part'] in BOX]
    for a,b in itertools.combinations(B,2):
        ax=np.argmax(abs(a[3])); 
        if np.argmax(abs(b[3]))!=ax: continue
        if not(abs(a[1][ax]-b[2][ax])<.6 or abs(b[1][ax]-a[2][ax])<.6): continue
        o=[min(a[2][i],b[2][i])-max(a[1][i],b[1][i]) for i in range(3) if i!=ax]
        if min(o)>9: C.append((a[0]['name'],b[0]['name'],'studs',round(o[0]*o[1]/400)))
    return C
for c in ('builder','tug'):
    print('==',c); Q=[q for q in robot(c)]
    for x in conns(Q):
        if 'tkR' in x[0]: continue
        print('  ',*x)
