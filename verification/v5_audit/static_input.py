"""Exploratory static-mode ablation on prior failures. Never mix with frozen hold-out scores."""
from fixed import *
print('tag,z,n,mae,L,W,H,V,pass',flush=True)
for tag,seed,yaw,light,box in [('D',8507,67,'bright',(160.,105.,70.)),('E',4227,25,'lowlight',(180.,120.,80.))]:
    for z,lim in [(2000,2),(3000,3)]:
        pair=np.zeros((2,720,1280),np.uint16)
        for i in range(8):
            l,r,gt,*_=render(z,1280,seed,yaw,light,idx=i,box=box)
            pair+=np.stack((l,r))
        l,r=((pair+4)//8).astype('uint8')
        v=fix(trim(refine(predict(l,r),6)),l,r)
        ok=v!=65535
        err=np.abs(fit(l,r,v)/np.r_[box,np.prod(box)]-1)*100
        print(tag,z,8,round(np.abs(v[ok]/64-gt[ok]).mean(),6),*np.round(err,4),int(np.all(err<lim)),sep=',',flush=True)
