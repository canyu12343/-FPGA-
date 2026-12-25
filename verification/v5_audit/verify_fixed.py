"""Frozen integer refinement plus optical edge fit, compared on the same holdout and reduced resolution."""
from fixed import *
from pathlib import Path
import ast
cases=ast.literal_eval((Path(__file__).with_name('validate.py').read_text('utf-8-sig').split('cases=')[1].split('print(')[0]).strip())
print('tag,w,z,mae,L,W,H,V,pass',flush=True)
for tag,seed,yaw,light,box in cases:
    for z,lim in [(500,1),(1000,1.5),(2000,2),(3000,3)]:
        w=960 if tag=='A' else 1280
        l,r,gt,*_=render(z,w,seed,yaw,light,box=box)
        q=np.load(OUT/f'm960_{z}_6.npy') if w==960 else trim(refine(predict(l,r),6))
        v=fix(q,l,r)
        ok=v!=65535
        err=np.abs(fit(l,r,v)/np.r_[box,np.prod(box)]-1)*100
        print(tag,w,z,round(np.abs(v[ok]/64-gt[ok]).mean(),6),*np.round(err,4),int(np.all(err<lim)),sep=',',flush=True)
