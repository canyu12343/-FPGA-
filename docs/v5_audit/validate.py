"""Parameters frozen AFTER development on case A. Four unseen synthetic scenes B-E. Scoring labels stay outside fit."""
from extras import ncc
from planes import fit
from sweep import *
cases=[
('A',2026,28,'normal',(180.,120.,80.)),
('B',9301,12,'normal',(180.,120.,80.)),
('C',3215,42,'normal',(210.,135.,90.)),
('D',8507,67,'bright',(160.,105.,70.)),
('E',4227,25,'lowlight',(180.,120.,80.))]
print('case,seed,yaw,light,z,mae,L,W,H,V,pass',flush=True)
for tag,seed,yaw,light,box in cases:
    for z,limit in [(500,1),(1000,1.5),(2000,2),(3000,3)]:
        l,r,gt,*_=render(z,1280,seed,yaw,light,box=box)
        q=trim(refine(predict(l,r,96),6))
        q=ncc(q,l,r,5,1)
        if tag=='A':assert np.array_equal(q,np.load(OUT/f'ncc11log_{z}.npy'))
        pred=fit(l,r,q)
        ok=q!=65535
        mae=np.abs(gt[ok]-q[ok]/64).mean()
        err=abs(pred/np.r_[box,np.prod(box)]-1)*100
        print(tag,seed,yaw,light,z,round(mae,6),*np.round(err,4),int(np.all(err<limit)),sep=',',flush=True)

