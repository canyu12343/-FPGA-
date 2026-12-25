"""Weak coherent occluders must survive the same filter that admits speckle."""
from collections import Counter
from dev_pixels import require,np,cv2
from geometry_v11.studio import chart_contact as gate
from test_chart_contact import abrupt


def layer(d,j,kind):
    rng=np.random.default_rng(650174+j+d)
    width=110+j%3*40
    height=70+j%4*12
    x=105+17*(j%9)
    y=103+32*(j%6)
    lo=np.array((x,y),float)
    hi=lo+[width,height]
    v,u=np.mgrid[:480,:640]
    inside=(u>=x)&(v>=y)&(u<=x+width)&(v<=y+height)
    tilt=rng.normal(0.,.003,2)
    exact=tilt[0]*(u-x)+tilt[1]*(v-y)+d
    coeff=np.r_[tilt,d-tilt@lo]
    raw=np.where(inside,exact,d*.5)
    flags=np.full(raw.shape,195,"u1")
    if kind=="islands":
        # Separated 5x3 runs. The location along adjacent rows varies.
        step=21
        perturb=(u+8*(v//4)+j)%step
        mix=inside&(perturb<5)&(v%4<3)
        raw[mix]+=rng.uniform(.18,.9)*d
        flags[mix]=2
    if kind in ("pole","bar","diagonal","strong"):
        center=x+width*.5
        up=y+height*.5
        if kind=="bar":mask=abs(v-up)<=5
        elif kind=="diagonal":mask=abs(u-center-.47*(v-up))<6
        else:mask=abs(u-center)<=5
        raw[mask]=1.45*d
        if kind!="strong":flags[mask]=2
    q=np.rint(64*raw).astype("u2")
    return (None,None,q,flags),lo,hi,coeff


def tests():
    cv2.setNumThreads(1)
    scores=Counter()
    for d in (6,9,18,36):
        for j in range(12):
            for kind in ("clear","islands","pole","bar","diagonal","strong"):
                data,lo,hi,coeff=layer(d,j,kind)
                for name,func in (("raw",abrupt),("geometry",gate.layer_test)):
                    try:func(data,lo,hi,coeff)
                    except ValueError as ex:
                        if str(ex)!="nearer_layer":raise
                    else:scores[name+"_"+kind]+=1
    print(dict(scores))
    for k in ("clear","islands"):require(scores["geometry_"+k]==48,k)
    for k in ("pole","bar","diagonal","strong"):require(scores["geometry_"+k]==0,k)
    print("PASS 96 clean and isolated distortions, 192 opaque crossings")


if __name__=="__main__":
    tests()
