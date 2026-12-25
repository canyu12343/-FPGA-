"""Verify reverse right-WTA and the four-candidate uniqueness reduction, without changing the golden model."""
import numpy as np
rng=np.random.default_rng(1827)
tests=pixels=0
for d in [8,32,64,96,128]:
    for w in [17,64,135,640,1280]:
        for levels in (1,3,536):
            s=rng.integers(0,levels,(w,d),dtype=np.int32)
            # Mask x < d in the proposed implementation and the reference.
            s[np.arange(d)[None,:]>np.arange(w)[:,None]]=1023
            ref=np.full_like(s,1023)
            for k in range(min(w,d)):
                ref[:w-k,k]=s[k:,k]
            answer=np.argmin(ref,axis=1)
            prev=np.full(d+1,1023*256+255)
            result=np.empty(w,dtype=int)
            for x in range(w-1,-1,-1):
                prev[:d]=np.minimum(s[x]*256+np.arange(d),prev[1:])
                result[x]=prev[0]%256
            np.testing.assert_array_equal(result,answer)
            idx=np.argsort(s,axis=1,kind="stable")[:,:4]
            cost=np.take_along_axis(s,idx,axis=1)
            c2=np.where(abs(idx-idx[:,0:1])>=2,cost,1023).min(axis=1)
            ref2=np.where(abs(np.arange(d)-idx[:,0:1])>=2,s,1023).min(axis=1)
            np.testing.assert_array_equal(c2,ref2)
            tests+=1
            pixels+=w
print("PASS: reverse WTA and top-four uniqueness vs independent direct indexing,",tests,"rows,",pixels,"pixels")
