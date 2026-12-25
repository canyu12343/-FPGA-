"""Check the full derivative including covariance gradients and profiled levels."""
from rig_replay_v10 import prepared,np,require
from geometry_v10.opaque_desk import setup,eye_term,unpack

def test():
    count=0
    max_abs=pe=0.
    for j,k,arr,cam,rec,blank,h,bg,seed in prepared():
        if j not in (1,2,42,43):
            if j>43:break
            continue
        sc=unpack(rec["table"])
        p=np.array(seed["start"]["start"])
        v=np.r_[p,.953]
        steps=np.r_[1.,1.,1./max(v[3:6]),1.,1.,1.,.24]
        for e in range(2):
            o=setup(arr[e],blank[e],p,sc,e,rec)
            g=eye_term(o,v,sc,e)["g"]*steps
            def at(delta):return eye_term(o,v+delta,sc,e)["loss"]
            eps=.000015
            num=np.array([(at(u)-at(-u))/(2.*eps) for u in np.diag(eps*steps)])
            err=np.abs(num-g)
            pe=max(pe,float(np.max(err/np.maximum(2.,abs(num)))))
            max_abs=max(max_abs,float(err.max()))
            count+=len(err)
    print("components",count,"max_abs",max_abs,"scaled_error",pe)
    require(count==56 and pe<.002,"profile gradient")
if __name__=="__main__":test()

