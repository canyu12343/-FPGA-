"""Synthetic stereo planes. Pixel alignment does not use synthetic depth images."""
from dev_pixels import cv2, np, require
from geometry_v11.quality import photo_bundle as photo


def trial():
    rng=np.random.default_rng(4893)
    y,x=np.mgrid[:480,:640]
    phases=rng.uniform(-np.pi,np.pi,36)
    freq=rng.uniform(-.75,.75,(2,36))
    def signal(u,v):
        z=np.zeros_like(u,dtype=float)
        for (p,q),r in zip(freq.T,phases,strict=True):
            z+=np.sin(p*u+q*v+r)
        return z
    def sensor(lamp,image):
        z=lamp+image+rng.normal(0,.6,image.shape)
        return np.clip(z+.5,0,255).astype("u1")
    left=sensor(123,9*signal(x,y))
    v,u=np.mgrid[46:430:31,135:572:27].reshape(2,-1)
    for dx,dy,d,cx,cy in [(.32,-.42,35.1,.009,.03),(-.17,.65,12.8,-.02,.005),
                           (.22,.13,6.24,.0031,-.003),(0.,0.,17.,0.,0.)]:
        # Analytical inverse of x_R=x_L-d-cx*(x_L-320)-cy*(y_L-240), y_R=y_L+dy.
        rr=(x+d+dx-320*cx+cy*(y-dy-240))/(1.-cx)
        right=sensor(130,7*signal(rr,y-dy))
        initial=d+cx*(u-320)+cy*(v-240)
        guess,vert,good,_,_=photo.correlate((left,right),u,v,initial,np.full(u.shape,cx),np.full(u.shape,cy))
        p=np.percentile(abs(guess[good]-dx),[50,95])
        print(good.sum(),len(v),"vertical error",round(vert-dy,4),"horizontal",p.round(5))
        require(good.sum()>=.96*len(v) and abs(vert-dy)<.035 and p[1]<.05,"alignment bias")
    flat=np.full_like(left,190)
    _,_,good,_,_=photo.correlate((left,flat),u,v,initial,0.*u,0.*v)
    require(not good.any(),"blank right eye used")
    print("PASS image residual check, lacking texture rejected")


if __name__=="__main__":
    trial()
