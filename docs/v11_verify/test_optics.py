"""Hardware-free equivalence including reserved bits, image rims and Jacobians."""
from dataclasses import replace
import itertools
from test_automatic import fixture, exposure, require, cv2, np
from udp_contest_v9 import DTYPE, reliable
from geometry_v11 import field_corner, field_rim
from geometry_v11.optics import native, anchor, rim
from geometry_v11.joint import lines


def random_evidence():
    v = np.zeros((8,480,640), DTYPE)
    rng = np.random.default_rng(98765)
    q, c = v["disp_q"], v["conf"]
    for name in ("left", "right", "raw_left", "raw_right", "conf"):
        v[name] = rng.integers(0,256,q.shape,dtype="u1")
    q[:] = rng.choice([0,1,15,16,17,22,24,25,26,729,6130,6143,6144,65535],q.shape)
    q[:,140:260] = rng.integers(550,610,q[:,140:260].shape,dtype="u2")
    c[:,140:] = rng.choice([2,194,194,194,194,194,194,210],q[:,140:].shape)
    # All rank permutations, binary patterns and two boundary codes.
    q.reshape(8,-1)[:,:40320] = np.array(list(itertools.permutations(range(332,340)))).T
    c.reshape(8,-1)[:,:40320] = 194
    c[:,0,:256] = np.where(np.arange(256)[None,:] & (1<<np.arange(8)[:,None]),194,0)
    q[:,0,:256] = np.array([1,25,16,17,31,32,33,40])[:,None]
    test = native.Evidence(v)
    for a,b in zip((*test.observed,*test.eyes),
                   (*field_corner.observed(v),*field_rim.data8(v)[:2]),strict=True):
        require(np.array_equal(a,b),"burst median, veto or eye mean mismatch")
    for k,part in enumerate([slice(None),slice(None,4),slice(4,None)]):
        x,f = q[part],c[part]
        good = reliable(x,f)
        strong = good & ((f&192)==192)
        ranked = np.sort(np.where(strong,x,65535),axis=0)
        med = np.take_along_axis(ranked,(strong.sum(0)//2)[None],axis=0)[0]
        mask = (strong & (abs(x.astype(int)-med)<=16)).sum(0)>=len(x)//2
        count = (good & (abs(x.astype(int)-x[-1])<16)).sum(0)
        votes = np.where(strong[-1] & (count>=3), count, 0)
        for a,b in ((test.med[k],med),(test.pairs[k],mask),(test.pool[k],votes)):
            require(np.array_equal(a,b),"bad split or pool")
    for frames in (v[:7],v[:,::2],v[:,:,::-1],q):
        try:
            native.Evidence(frames)
        except ValueError:
            continue
        raise AssertionError("wrong layout allowed")
    return test.eyes


def scans(c,eyes):
    chart = native.Chart((c.n,c.h),c.cam)
    gen = np.random.default_rng(234)
    for i,im in enumerate(eyes):
        for size in ((120,), (96,201), (63,104), (480,640)):
            x = gen.uniform(-423.,423.,size)
            y = gen.uniform(-349.,370.,size)
            a = gen.uniform(.25,96.,size)
            for u,v in zip(c.sample(im,x,y,a,i),chart.sample(im,x,y,a,i),strict=True):
                require(np.array_equal(u,v),"rectified interpolation mismatch")


def check_rim(c):
    lid=rim.lid
    gen=np.random.default_rng(318)
    worst=np.zeros(2)
    for _ in range(65):
        ends=gen.uniform(-240,10),gen.uniform(30,260)
        L,R=ends;di=gen.uniform(4.,70.)
        a,b=gen.uniform(.78,1.15,2)*di
        m=(b-a)/(R-L)
        line=rim.field_face.Plane(m,a-L*m,L,R,180.,100.)
        if line.intercept<.2:continue
        z0=np.array([a,b,c.h,c.h*.59,c.h*gen.uniform(.15,.55),gen.uniform(-4.,7.)])
        cols=np.linspace(*ends,35)
        sticks=(cols,np.ones_like(cols)*di)
        obs=[(cols*i,np.zeros_like(cols)) for i in [1.,1.,.77]]
        lin=rim.Residual(c,line,sticks,obs,z0)
        def reference(z):
            sl=(z[1]-z[0])/(R-L)
            body=lid.Model(replace(line,slope=sl,intercept=z[0]-sl*L),*z[2:5])
            rays=[lid.level_y(c,body,z[j+2],row[0],j,z[5])-row[1] for j,row in enumerate(obs)]
            return np.concatenate(((body.plane.at(cols)-sticks[1])/.19,np.concatenate(rays)/.7,[(z[2]-c.h)/4.,z[5]/3.],(z[:2]-z0[:2])/.55))
        v,J=lin.value(z0)
        delta=np.diag(np.maximum(abs(z0),1.)*1.e-5)
        JJ=np.stack([(reference(z0+h)-reference(z0-h))/(2.*h[i]) for i,h in enumerate(delta)],axis=1)
        worst=np.maximum(worst,[np.max(abs(v-reference(z0))),np.max(abs(J-JJ))])
    require(worst[0]<1.e-9 and worst[1]<1.e-5, "rear rim derivative")
    return worst


def deriv(c,shape,colors,code):
    l,r,q,conf = exposure(colors,code,24)
    pts = np.asarray(shape["corners"])
    obj = anchor.Linearization(c,(l,r),q,reliable(q,conf),pts)
    v = np.linspace(-.03,.06,9)
    vals,analytic = obj.value(v)
    new = obj.local.model(v)
    uv = lines.projection(new,c.cam)
    check = np.concatenate(((obj.edges.distance(uv)/obj.edges.spread).ravel(),
                            obj.points.error(new,c.cam)*obj.points.inverse_sigma,
                            obj.local.prior(v,new)))
    require(np.max(abs(vals-check))<1.e-7, "different objective")
    h = 1.e-5
    sample = np.stack([(obj.value(v+t)[0]-obj.value(v-t)[0])/(2*h) for t in h*np.eye(9)],axis=1)
    delta = float(np.max(abs(sample-analytic)))
    require(delta<1.e-5,"nonlinear Jacobian mismatch")
    return delta


def run():
    cv2.setNumThreads(1)
    require(native.connect(),"run build_optics.py first")
    eyes = random_evidence()
    c,shape,colors,code = fixture(1100.,202.,304.,185.,np.deg2rad(14.))
    scans(c,eyes)
    print("three-line derivative",check_rim(c))
    print("two-wall derivative",deriv(c,shape,colors,code))
    print("PASS all 8! orderings, 256 missing subsets, split votes, border scans, two derivatives")


if __name__=="__main__":
    run()
