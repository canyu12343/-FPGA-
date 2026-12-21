"""Check ideal geometry and flat-table ambiguity without loading any field images."""
from dev_pixels import np,cv2,require
from geometry_v11 import binocular_shell as s,measure as m
from silhouette_seed_v10 import unpack


def test():
    for w,h in ((640,480),(1280,720)):
        for dy in (-.4,0.,.21):
            cam=dict(fx=w*.95,fy=w*.96,cx=w*.51,cy=h*.5,baseline_mm=30.,d_cx=0.)
            c=tuple(cam[k] for k in m.PARAMS)
            a=.45
            sc=unpack(dict(n=[0.,-np.cos(a),-np.sin(a)],b=1000.*np.sin(a)+48.,cam=c))
            from geometry_v11.reference import box
            for yaw in np.linspace(-.6,.6,11):
                pos=np.r_[np.array([0.,0.,1000.])@sc[2],yaw,158.,82.,96.]
                from silhouette_seed_v10 import geometry
                center,R=geometry(pos,sc)
                basis=R@np.diag(pos[3:])
                pts=np.array([center+basis@(np.array([j,k,i])-.5)
                           for k in (0,1) for j in (0,1) for i in (0,1)])
                solid=m.geometry(pos[3:],pts,cam,sensor=(w,h))
                frame=s.Frame(solid,cam,dy)
                uv=frame.project(np.zeros(6))["uv"]
                require(max(np.max(abs(uv[i]-solid[name]-[0.,dy*i])) for i,name in enumerate(
                                  ("left","right")))<1.e-6,"improper right registration")
                if w==640:
                    expect=box(pos,sc,cam)
                    require(np.max(abs(np.array(expect["corners"])-pts))<1.e-6,"index convention")
            # A contrast rectangle printed on the observed table must not
            # establish a cuboid with nonzero height.
            y,x=np.mgrid[:h,:w]
            f,g,cx,cy,B,_=c
            floor=-f*B/sc[1]*(sc[0][1]*(y-cy)/g+sc[0][2])
            q=np.rint(floor*64).clip(1,6080).astype("u2")
            mask=np.full_like(q,239,dtype="u1")
            inside=np.array([[200,180],[315,180],[315,240],[200,240]],float)
            curve=s.Curve(inside,np.array([257.,210.]),np.array([200,180,315,240]),6780.,100.,10.,1)
            require(s.relief(curve,q,mask,sc,.03) is None,"planar texture")
            q[180:240,200:315]+=128
            require(s.relief(curve,q,mask,sc,.03) is not None,"real foreground")
            mask.fill(0)
            require(s.relief(curve,q,mask,sc,.03) is None,"no confidence")
    print("PASS projection, 66 orientations and registrations, flat print and missing Q6")


if __name__=="__main__":test()
