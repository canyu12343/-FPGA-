"""Differential and projective checks independent of the live solver."""
from test_contest_measure import np,cv2
from rigid_stereo_fit_v9 import plane,constraint
from silhouette_v71 import rot
from itertools import product


def scene(angle=28.):
    n=np.r_[0.,-np.cos(np.deg2rad(angle)),-np.sin(np.deg2rad(angle))]
    A=np.column_stack((np.cross(n,[1.,0.,0.]),np.array([-1.,0.,0.])))
    cam=(614.,615.,319.9,241.6,30.397,.15)
    q=np.r_[900.,23.,.54,67.,175.,44.]
    return q,(n,491.,A,cam)


def main():
    rng=np.random.default_rng(10240)
    count=0
    for pitch in (17.,29.,47.,62.):
        pose,data=scene(pitch)
        n,b,A,cam=data
        fx,fy,cx,cy,B,dc=cam
        for theta in (.231,.47,.9,1.08,1.21,-.84):
            q=pose.copy()
            q[2]=theta
            for face in range(3):
                p,j=plane(q,data,face)
                # Poles are outside a texture patch. Every 3-D point on this
                # face has the predicted disparity in the original left ray.
                R=rot(q[2])
                offset=q[:2]@R
                for u,v in product((-.23,.12),(.15,.33)):
                    amount=np.array([u,v,.4])
                    amount[face]=1. if face==2 else -np.sign(offset[face])*.5
                    xyz=A@(q[:2]+R@(amount[:2]*q[3:5]))+n*(amount[2]*q[5]-b)
                    assert abs(p@(xyz/xyz[2])-fx*B/xyz[2])<1.e-9
                test=dict(axis=face,ray=[*rng.uniform(-.11,.11,2),1.],disparity=17.2,uncertainty=.07)
                _,g=constraint(q,data,test)
                for i in range(6):
                    d=np.zeros(6);d[i]=1.e-6 if i==2 else 5.e-5
                    dp=(plane(q+d,data,face)[0]-plane(q-d,data,face)[0])/(2*d[i])
                    dv=(constraint(q+d,data,test)[0]-constraint(q-d,data,test)[0])/(2*d[i])
                    assert np.allclose(j[:,i],dp,rtol=1.e-6,atol=1.e-7)
                    assert np.isclose(g[i],dv,rtol=1.e-6,atol=1.e-7)
                    count+=1
    q,data=scene()
    q[2]=0.
    for case in (q,):
        try:plane(case,data,1)
        except ValueError as ex:assert str(ex)=="one_eye_only"
        else:raise AssertionError("nonvisible side")
    print("PASS",count,"face differentials and true projected disparity on 288 independent points")


if __name__=="__main__":main()

