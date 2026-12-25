"""Camera-free equivalence and perturbation tests for right-source row fitting."""
from dev_pixels import cv2,np,require
from geometry_v11.quality import epipolar_field as f


def inject(seed,curve,*,dx=23,contrast=.9):
    rng=np.random.default_rng(seed)
    y,x=np.mgrid[:480,:640].astype("f")
    a=rng.normal(128,43,(480,640)).astype('f')
    a=cv2.GaussianBlur(a,(5,5),.72)
    image=np.empty(a.shape,dtype=f.DTYPE)
    image["left"]=np.clip(np.rint(a),0,255)
    u=x+dx
    v=y-f.basis(np.stack([x,y],axis=-1).reshape(-1,2),len(curve)).dot(curve).reshape(480,640).astype("f")
    b=cv2.remap(a,u,v,cv2.INTER_CUBIC)
    image["right"]=np.clip(np.rint(b*contrast+8.+rng.normal(0,.9,b.shape)),0,255)
    image["disp_q"]=64*dx
    image["conf"]=0xc2
    return image


def proof():
    cv2.setNumThreads(1)
    rng=np.random.default_rng(469313)
    spread=[]
    for i,b in enumerate([[0],[.32],[-.51],[.38,.23,-.17],[-.62,-.28,.11],
                           [0.,.2,.2,.1,-.3,-.1]]):
        image=inject(122+i,b)
        shot=f.rows(image)
        require(len(shot)>400,"textured support")
        estimate=f.estimate([shot],len(b))
        xy=rng.uniform(32,[603.,457.],(300,2))
        abs_err=abs(estimate.at(xy)-f.basis(xy,len(b))@b)
        spread.append(float(np.percentile(abs_err,95)))
        shot[::7,2]+=rng.choice([-1.,1.],len(shot[::7]))
        contaminated=f.estimate([shot],len(b))
        require(max(abs(np.array(contaminated.coefficients)-b))<.06,"outliers")
        image["conf"]=0
        require(len(f.rows(image))==0,"unreliable rays")
        print(i,len(shot),np.round(estimate.coefficients,4),round(spread[-1],5),flush=True)
    for case in ([],[np.empty((0,7))],[np.zeros((25,7))],[np.full((22,7),np.nan)]):
        try:f.estimate(case)
        except ValueError:continue
        raise AssertionError("invalid input")
    require(max(spread)<.06,"curve")
    print("PASS sensor-free sign, translation, rotation, scale, missing evidence and contamination")


if __name__=="__main__":
    proof()
