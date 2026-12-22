"""Numerical and bounds checks, all generated in memory. No board I/O."""
from dev_pixels import require,np,cv2
from geometry_v11 import surface_native as sn,surface_alignment as align
import desk_registration_v9 as reg
from panel_pose_v9 import integral


def blocked(f,*args):
    try:f(*args)
    except ValueError:return
    raise AssertionError("invalid domain")


def samples():
    rng=np.random.default_rng(9625)
    n=2000
    pixels=rng.integers([4,6,6],[476,634,634],size=(n,3),dtype=np.int32)
    pixels[:2]=[[4,6,633],[475,633,6]]
    images=[rng.integers(0,256,size=(480,640),dtype="u1") for _ in range(2)]
    y,x,xr=pixels.T
    tiles=reg.patch(images[0],y,x),reg.patch(images[1],y,xr)
    maximum=np.zeros(6)
    z=rng.uniform(-1.5,1.5,n+1)
    z[1:3]=[-1.5,1.5]
    for dy in (0.,-.75,.75,.147,-.312):
        z[0]=dy
        a=sn.projected(images,pixels,z)
        b=np.array(reg.sample(tiles[0],z[1:],-.5*dy)+reg.sample(tiles[1],-z[1:],.5*dy))
        maximum=np.maximum(maximum,np.max(abs(a-b),axis=1))
    require(np.all(maximum<.012) and np.max(maximum[[0,3]])<.004,"registration difference")
    blocked(sn.projected,images,pixels,z.astype("f"))
    blocked(sn.projected,images,pixels[:,::-1],z)
    for bad in (2.,np.nan,-np.inf):
        z[-1]=bad
        blocked(sn.projected,images,pixels,z)
    z[-1]=.2
    pixels[-1,2]=634
    blocked(sn.projected,images,pixels,z)
    print("PASS symmetric value and derivative",maximum)


def cells():
    rng=np.random.default_rng(6078)
    cam=(578.,579.,319.5,221.,30.4,-.325)
    p=np.array([.673,20.573,12.14255])
    y,x=np.ogrid[:480,:640]
    field=(x-cam[2])*(p[0]/cam[0])+(y-cam[3])*(p[1]/cam[1])+p[2]+cam[5]
    q=np.rint((field+rng.normal(0,.033,size=field.shape))*64).astype("u2")
    for prop in (0.,.04,.12,.22):
        c=(rng.uniform(size=field.shape)>prop).astype("u1")*130
        poly=rng.uniform(140.,360.,size=(8,2))
        a=reg.sites(q,c,cam,p,.032,poly)
        b=align.collect(q,c,cam,p,.032,poly)
        require(all(np.array_equal(i,j) for i,j in zip(a,b,strict=True)),"wrong subset")
    c.fill(0)
    blocked(align.collect,q,c,cam,p,.032,poly)
    print("PASS same trusted table cells and stable tie breaks")


def panels():
    rng=np.random.default_rng(162)
    pts=rng.uniform([-8,-8],[38,47],size=(4000,2))
    quads=np.array([[[9.,-1.],[25.,12.],[30.,42.],[-.02,31.]],
                   [[1.,12.],[26.,12.],[26.,12.8],[1.,12.8]],
                   [[0.,0.],[1.2,0.],[1.2,22.],[0.,22.]]])
    J=np.eye(8).reshape(4,2,8)
    maximum=np.zeros(3)
    for blur in (.45,.7,.97,1.3,1.89):
        native=sn.panel(pts,quads,blur)
        for a,uv in zip(native,quads,strict=True):
            y,d=integral(pts,uv,J,blur)
            delta=[np.max(abs(a[:,0]-y)),np.max(abs(a[:,1]-d[:,-1])),
                   np.max(abs(a[:,2:]-d[:,:8]))]
            maximum=np.maximum(maximum,delta)
    require(np.max(maximum)<4.e-5,"Gaussian area or derivative")
    blocked(sn.panel,pts,quads,.1)
    blocked(sn.panel,pts,quads[:,::-1],1.)
    blocked(sn.panel,np.full((4,2),np.nan),quads,1.)
    print("PASS optics including subpixel panels, area / blur / vertex",maximum)


if __name__=="__main__":
    cv2.setNumThreads(1)
    sn.build()
    samples()
    cells()
    panels()
