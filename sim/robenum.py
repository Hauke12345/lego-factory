import sys, types, numpy as np, collections, json
sys.path.insert(0,__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', 'src'))
L=types.ModuleType('ldr'); L.part=lambda n: dict(tris=np.zeros((1,3,3)),snaps=[],title=n,cols=np.zeros(1)); L.LDU=.0004; L.COLOURS={}
sys.modules['ldr']=L
import asm2, periph, worker2, mods, shoulder, lowmods
from asm2 import P
def robot(cfg):
    P.clear(); M=np.eye(4)
    worker2.build(M0=M,tag='rob',body='r',P=P,modules={'core','trackL','trackR'})
    if cfg=='builder':
        periph.kit('A','motor',M@periph.M0REF_INV,'r'); periph.kit('B','sensor',M@periph.M0REF_INV,'r')
    if cfg=='tug':
        lowmods.eye_on_unit(M,'r'); shoulder.module(M,0.0,body='r',plug_body='r')
    if cfg=='full': 
        P.clear(); worker2.build(M0=M,tag='rob',body='r',P=P)
    return [dict(p) for p in P]
if __name__=='__main__':
    for c in ('builder','tug','full'):
        Q=robot(c); print('=====',c,len(Q))
        cnt=collections.Counter(q['part'] for q in Q); print(cnt)
        for q in Q:
            if q['part']=='3873' or 'tkR' in q['name']: continue
            print(q['name'],q['part'],q['col'],np.round(q['M'][:3,3]).astype(int),'x',np.round(q['M'][:3,0]).astype(int),'y',np.round(q['M'][:3,1]).astype(int))
