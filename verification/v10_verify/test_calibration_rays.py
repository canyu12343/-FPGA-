"""Analytic stereo controls. Independent computations exercise signs and units."""
from calibration_rays import np, cv2, require, lens, params, perturb, sensor, audit, jackknife, extent
from itertools import product

def camera():
    a=np.array([[616.,0.,318.],[0.,609.,242.],[0.,0.,1.]])
    b=np.array([[620.,0.,319.],[0.,610.,241.],[0.,0.,1.]])
    d=np.array([-.19,.04,.001,-.0008,.008])
    e=np.array([-.14,.03,-.0008,.0005,.009])
    # Test nonzero disparity offset and unequal focal lengths.
    u=np.array([[627.,0.,316.,0.],[0.,625.,243.,0.],[0.,0.,1.,0.]])
    v=u.copy()
    v[0,2]-=.375
    v[0,3]=-u[0,0]*30.4
    rot=lambda p:cv2.Rodrigues(np.array(p,dtype=float))[0]
    return lens(dict(K1=a,K2=b,D1=d,D2=e,R1=rot([.004,.011,.009]),R2=rot([-.006,.002,-.015]),P1=u,P2=v))

def target(center=(30.,-5.,800.),dims=(150.,66.,32.),r=(.26,.43,.65)):
    x=np.array(list(product((-.5,.5),repeat=3)))*np.asarray(dims)
    return x@cv2.Rodrigues(np.asarray(r,float))[0].T+np.array(center)

def fail(f,s):
    try:f()
    except ValueError as e:
        require(s in str(e),repr(e)+" expected "+s)
        return
    raise AssertionError("missing rejection "+s)

def tests():
    base=camera()
    sz=640,480
    n=0
    scales=[.99,1.,1.015,1.008]
    bank=[]
    for scale in scales:
        m=base["P2"].copy()
        m[0,3]*=scale
        bank.append(lens(dict(base,P2=m)))
    require(np.allclose(params(base),[627.,625.,316.,243.,30.4,.375]),"bad camera convention")
    for z in (500.,1000.,2000.,3000.):
        p=target([.07*z,.03*z,z])
        ray=sensor(p,base,sz)
        for scale,a in zip(scales,bank):
            sol,dy=perturb(ray,base,a)
            require(np.allclose(p*scale,sol,rtol=1.e-9,atol=1.e-6) and max(abs(dy))<1.e-7,"incorrect scale")
            n+=1
        report=audit(p,base,bank,sz)
        expect=[1.5]*3+[100.*(1.015**3-1.)]
        require(np.allclose(report["axes_pct"]["worst"],expect,atol=1.e-6,rtol=1.e-9),"wrong dimensions")
        # Change the common rectified orientation only, by a rotation about
        # the physical stereo baseline. The original left coordinates must
        # be recovered even though the projected row numbers have changed.
        rot=cv2.Rodrigues(np.array([.137,0.,0.]))[0]
        alt=lens(dict(base,R1=rot@base["R1"],R2=rot@base["R2"]))
        out,dy=perturb(ray,base,alt)
        require(np.allclose(p,out,atol=1.e-6,rtol=1.e-9) and max(abs(dy))<1.e-7,"wrong rotation")
    fail(lambda:lens(dict(base,P2=-base["P2"])),"invalid_lens")
    fail(lambda:lens(dict(base,R1=-base["R1"])),"invalid_lens")
    fail(lambda:audit(p,base,bank,sz,np.ones(8)),"invalid_fixed_weights")
    fail(lambda:audit(p,base,bank[:2],sz),"missing_jackknife_folds")
    fail(lambda:sensor(p+[9000.,0.,0.],base,sz),"unsupported_sensor_footprint")
    fail(lambda:sensor(-p,base,sz),"invalid_target")
    x=jackknife([[1.,1.],[2.,-2.],[3.,0.]])
    require(np.allclose(np.asarray(x["covariance"]),[[4/3,-2/3],[-2/3,28/9]]),"jackknife centering")
    print("PASS",n,"homotheties, 4 rotations, axis and volume, jackknife and 6 controls")
if __name__=="__main__":tests()
