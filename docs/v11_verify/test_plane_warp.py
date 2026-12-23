"""Analytic two-wall texture projection and independent orientation checks."""
from dataclasses import replace
from dev_pixels import np,cv2,require
from geometry_v11.quality import plane_warp as p
from geometry_v11 import measure


def example(angle,z,offset,vertical,delta,rng):
    # Define a non-centred rig with different rectified principal points.
    c=dict(cx=325.,cy=231.,fx=601.,fy=613.,d_cx=.37,baseline_mm=30.4)
    a=np.deg2rad(angle)
    axes=np.array([[0.,-1.,0.],[-np.cos(a),0.,np.sin(a)],[np.sin(a),0.,np.cos(a)]])
    side=np.array([.38,.35,.33])*z
    middle=np.array([c["baseline_mm"]*.5,0.,0.])
    bottom=np.array([.025,.19,1.])*z+middle
    pose=p.pg.Pose(bottom+.5*side@axes,axes,side,c)
    v,u=np.mgrid[160:302:2,270:416:2].reshape(2,-1)
    j=(u>340)
    ok=abs(u-340)>12
    v,u,j=v[ok],u[ok],j[ok]
    bins,group=np.unique(u//16+100*(v//16),return_inverse=True)
    dom=p.geometry(pose,np.where(j,1,2),u,v,group,np.full(len(u),.4),())
    n=axes@cv2.Rodrigues(np.deg2rad(delta)*axes[0])[0].T
    images=[]
    y,x=np.mgrid[:480,:640]
    for k,s in enumerate((.5,-.5)):
        # Generate the two eyes from analytic rays, not the forward code.
        # Invert the planar stereo mapping to reach the central camera.
        target=bottom-middle
        anchor_x=c["cx"]+.025*c["fx"]-.5*c["d_cx"]
        peak=c["fx"]*c["baseline_mm"]/z+offset
        a=(x>anchor_x+s*(peak+c["d_cx"]))
        m=np.where(a,1,2)
        slopes=peak*n[:,0]/(c["fx"]*(n@(target/z)))
        center=(x-s*(peak+c["d_cx"]-anchor_x*slopes[m]))/(1.+s*slopes[m])
        row=y+s*vertical
        tex=18*np.sin(.53*center-.41*row)+13*np.cos(.38*center+.55*row)+13*np.sin(.17*center-.63*row)
        tex+=9*np.cos(.71*center+.17*row)
        images.append(np.rint((.89 if k else 1.1)*tex+123.+k*7.+rng.normal(0.,.5,x.shape)).astype("u1"))
    return replace(dom,eyes=images)


def check(dom):
    for free in [False,True]:
        state=np.array([.025,-.23,.07]+([-.01,.04] if free else []))
        residual,j,*_=p.observe(dom,state)
        h=.00002
        def err(d):
            return p.observe(dom,state+d)[0]
        num=np.array([(err(dx)-err(-dx))/(2*h) for dx in np.eye(len(state))*h]).T
        rel=np.linalg.norm(j-num)/np.linalg.norm(num)
        require(rel<.002,"photometric Jacobian")


def trial():
    rng=np.random.default_rng(24629)
    cases=[(28,550,.08,-.35,1.4),(38,960,-.06,.55,-2.8),
           (49,2100,.03,.2,3.1),(59,3000,-.05,-.48,-3.7)]
    for i,case in enumerate(cases):
        dom=example(*case,rng)
        if i==0:check(dom)
        x,log=p.turn(dom)
        e=abs(x-np.array([np.deg2rad(case[4]),case[3],case[2]]))
        e[0]=np.degrees(e[0])
        print(case[1],"mm turn_deg, vertical_px, anchor_px",np.round(e,5))
        require(np.all(e<[.38,.03,.025]),"transfer mismatch")
    flat=np.full_like(dom.eyes[1],137)
    try:p.turn(replace(dom,eyes=[dom.eyes[0],flat]))
    except measure.NUMERIC as e:require(str(e)=="insufficient_stereo_texture","bad rejection")
    else:raise AssertionError("used blank eye")
    print("PASS analytical stereo surfaces and blank control")


if __name__=="__main__":trial()
