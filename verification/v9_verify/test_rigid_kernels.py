"""Self-contained geometry checks. No dataset or camera is opened."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from workstation_depth_v9 import np,cv2
from observed_cuboid_v9 import entrance,sensor_loss
from rigid_kernels_v9 import project_jacobian,entering,signed_rim,FixedEdges,edge_integrals,FixedProjection
from contour_likelihood_v9 import oriented
from contour_psf_v9 import pixel_terms
from silhouette_v71 import project


def centered(q,fn):
    values=[]
    for i in range(len(q)):
        h=1.e-7 if i==2 else 1.e-5
        a,b=q.copy(),q.copy()
        a[i]-=h
        b[i]+=h
        values.append((fn(b)-fn(a))/(2*h))
    return np.stack(values,axis=-1)


def check():
    rng=np.random.default_rng(2609)
    cam=601.,612.,316.,242.,30.4,1.72
    fb=cam[0]*cam[4]
    rays=np.column_stack((rng.uniform(-.2,.2,(210,2)),np.ones(210)))
    for angle,theta in ((.38,.28),(.45,-.51),(.57,1.51),(1.15,-.17)):
        n=np.array([.018,-np.cos(angle),-np.sin(angle)])
        n/=np.linalg.norm(n)
        ax=np.cross(n,[1.,0.,0.])
        ax/=np.linalg.norm(ax)
        basis=np.column_stack((ax,np.cross(n,ax)))
        q=np.array([1000.*np.cos(angle),60.,theta,157.,85.,60.])
        b=1000*np.sin(angle)+62
        left=lambda x:project(x,n,b,basis,cam,0)
        for eye in (0,1):
            v,j=project_jacobian(q,n,b,basis,cam,eye)
            fn=lambda x:project(x,n,b,basis,cam,eye)
            np.testing.assert_allclose(v,fn(q),atol=2.e-10)
            np.testing.assert_allclose(j,centered(q,fn),rtol=1.e-5,atol=2.e-6)
        y,j=entering(q,rays@basis,rays@n,fb,b)
        inv=lambda x:entrance(x,rays,fb,basis,n,b)
        np.testing.assert_allclose(y,inv(q),atol=1.e-10)
        np.testing.assert_allclose(j,centered(q,inv),atol=2.e-6,rtol=1.e-5)
        v,dv=project_jacobian(q,n,b,basis,cam,0)
        xy=rng.uniform(v.min(0)-4,v.max(0)+4,(360,2))
        sign=rng.choice([-1.,1.],len(xy))
        y,j=signed_rim(v,dv,xy,sign)
        loss=lambda x:sensor_loss(left(x),xy,sign)
        np.testing.assert_allclose(y,loss(q),atol=2.e-10)
        np.testing.assert_allclose(j,centered(q,loss),rtol=1.e-5,atol=2.e-6)
        hull=cv2.convexHull(v.astype("f"),returnPoints=False).ravel()
        for sigma in (.46,.85,1.57):
            a,g,t,_,_=pixel_terms(xy,v[hull],sigma)
            aa,gg,tt,_,_=edge_integrals(xy,v[hull],sigma)
            for orig,fast in [(a,aa),(g,gg),(g*t,gg*tt)]:
                np.testing.assert_allclose(orig,fast,atol=1.e-13,rtol=1.e-10)
        lines=[]
        f=np.array([.15,.5,.85])
        for e in (0,1):
            p=project(q,n,b,basis,cam,e)
            for i,k in zip(hull,np.roll(hull,-1)):
                tang=p[k]-p[i]
                normal=np.array([-tang[1],tang[0]])/np.linalg.norm(tang)
                target=p[i]+tang*f[:,None]+rng.normal(size=(3,2))*.1
                lines.append((e,i,k,f,normal,target,.67,1))
        di=inv(q)+rng.normal(size=len(rays))*.03
        vec=FixedProjection(lines)
        for shift in (0.,.0035,-.00012):
            test=q.copy();test[2]+=shift
            uv=[project(test,n,b,basis,cam,e) for e in (0,1)]
            old=np.concatenate([(uv[e][i]+f[:,None]*(uv[e][k]-uv[e][i])-target)@normal*wt
                                for e,i,k,f,normal,target,wt,_ in lines])
            np.testing.assert_array_equal(old,vec(*uv))
        img=rng.uniform(28,38,(480,640)).astype("f")
        cv2.fillConvexPoly(img,np.rint(v[hull]).astype('i'),184)
        for band in (12.,7.,4.,3.,1.5,1.):
            base=list(oriented(img,v,band,1,(104.,76.)))
            fast=list(oriented(img,v,band,1,(104.,76.),cached=True))
            assert len(base)==len(fast)>0
            for a,batch in zip(base,fast):
                for x,y in zip(a,batch):np.testing.assert_array_equal(x,y)
        for locked in (True,False):
            obj=FixedEdges(lines,n,b,basis,cam,rays,di,.07,(xy,sign),q,np.ones(6),locked)
            test=q[:5] if locked else q
            a=obj.fun(test)
            j=obj.jac(test)
            a[:]=123.
            assert not (obj.fun(test)==123.).all()
            np.testing.assert_allclose(j,centered(test,obj.fun),rtol=1.e-4,atol=4.e-5)
    print("PASS analytic projection / active ray / support line / robust residuals, free and locked height; optical integrals")


if __name__=="__main__":check()
