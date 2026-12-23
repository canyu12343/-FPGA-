"""No sensors. Check an intersecting support vs front barriers of varying depth."""
from dev_pixels import np,require
from geometry_v11.studio import chart_crossing as test
from geometry_v11.studio import guide_outline as outline


def setup(d,angle,shape):
    rng=np.random.default_rng(319+int(10*d)+angle)
    y,x=np.ogrid[:480,:640]
    x0,y0=320,224
    b,h=(88,52)
    u=x-x0
    v=y-y0
    a=np.deg2rad(angle)
    normal_x=.01*np.cos(a)
    normal_y=-.01*np.sin(a)
    model=np.array([normal_x,normal_y,d-x0*normal_x-y0*normal_y])
    poly=np.array([[x0-b,y0-h],[x0+b,y0-h],[x0+b,y0+h],[x0-b,y0+h]])
    front=d+normal_x*u+normal_y*v
    area=(abs(u)<=b)&(abs(v)<=h)
    outside=np.maximum(.64*front,front+.082*(v-h))
    q=np.where(area,front,outside)
    if shape=="post":q=np.where(abs(u-27)<=8,front*1.35,q)
    if shape=="bar":q=np.where(abs(v+17)<=10,front*1.35,q)
    if shape=="step":q=np.where(v>h,front*1.35,q)
    if shape=="pepper":q=np.where(rng.uniform(size=q.shape)<.12,front*1.6,q)
    q=np.clip(np.rint(64.*(q+rng.normal(scale=.065,size=q.shape))),0,6143).astype("<u2")
    c=np.where(rng.uniform(size=q.shape)<.25,0,195).astype("u1")
    return (None,None,q,c),poly,model


def test_profiles():
    results={}
    for d in (6.5,11.,19.,34.):
        for ang in (-26,0,26):
            for type_ in ("clear","pepper","post","bar","step"):
                data,poly,model=setup(d,ang,type_)
                try:
                    test.verify(data,poly,d)
                    blocked=False
                except ValueError as e:
                    require(str(e)=="crossing_layer","unrelated rejection")
                    blocked=True
                key=(type_,blocked)
                results[key]=results.get(key,0)+1
                if type_ in ("clear","step"):
                    edge=outline.blocked(poly,model,*data[2:])
                    require(edge==(type_=="step"),"border jump "+str((d,ang,type_)))
    print("barriers",results)
    for shape in ("clear","pepper","post","bar","step"):
        require(results.get((shape,shape not in ("clear","pepper")))==12,"sweep "+shape)
    print("PASS crossing layer 60 scenes")


if __name__=="__main__":test_profiles()
