import sys; sys.path.insert(0,'/home/claude/scripts')
import line3, lcheck, time, numpy as np, ldr, asm2
cfg=sys.argv[1]; PRE='kq_'
BB={}; EX=(np.array([-250,0,-60.]),np.array([60,0,60.]))
def bb(p):
    if p['part'] not in BB: g=lcheck.world_tris(dict(name='x',part=p['part'],col=0,M=np.eye(4),body='x')).reshape(-1,3); BB[p['part']]=(g.min(0),g.max(0)) if len(g) else (np.zeros(3),np.zeros(3))
    lo,hi=BB[p['part']]; c=(lo+hi)/2; h=(hi-lo)/2; M=p['M']; C=M[:3,:3]@c+M[:3,3]; H=abs(M[:3,:3])@h; return C-H,C+H
for t in [float(x) for x in sys.argv[2:]]:
    t0=time.time(); P=line3.build(line3.cycle(t/41,cfg)); t1=time.time()
    out=f"{cfg} t {t}: "; msgs=[]
    for s in 'AB':
        cs=[p for p in P if p['name'].startswith(s+PRE)]; B=[bb(p) for p in cs]; lo=np.min([b[0] for b in B],0)-8+EX[0]; hi=np.max([b[1] for b in B],0)+8+EX[1]
        Q=[p for p in P if 'ends' not in p and (lambda b:np.all(b[1]>lo) and np.all(b[0]<hi))(bb(p))]
        r=lcheck.run(Q,verbose=False); cl=r['clashes']; bf=r['bad_fits']; un=[u for u in r['unconnected'] if not any(k in str(u) for k in ('plug (23','_plug','crankQB','cr_arm','frame falls','(53401)','(53400)'))]
        out+=f"{s}: n {len(Q)} cs {len(cs)} CLASH {len(cl)}/{len(r['clashes'])} BAD {len(bf)} U {len(un)} | "; msgs+=cl[:8]+bf[:4]+un[:4]
    print(out+f"build {t1-t0:.0f} all {time.time()-t0:.0f}s",flush=True)
    for m in msgs: print('   ',str(m)[:170],flush=True)
