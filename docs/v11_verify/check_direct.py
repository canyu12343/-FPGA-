"""Numerics of a separate six-parameter reprojection estimator, no target labels."""
from pose_bank import np,measure as m
from geometry_v11 import direct_box as db
from geometry_v11.panels import project

def jacobians():
    cam=dict(fx=610.,fy=602.,baseline_mm=30.,cx=324.,cy=232.,d_cx=.14)
    t,y=np.deg2rad([29.,33.])
    h=np.array([0.,-np.cos(t),-np.sin(t)])
    u=np.array([1.,0.,0.])
    v=np.cross(h,u)
    B=np.stack([h,np.cos(y)*u+np.sin(y)*v,np.cos(y)*v-np.sin(y)*u])
    x=np.array([3.,54.,805.])+(db.CODE*[87.,180.,64.])@B
    b=m.geometry([180.,64.,87.],x,cam)
    s=db.Frame(b,cam)
    assert np.max(abs(s.project(np.zeros(6))["points"]-x))<1.e-8
    p=np.array([1.,2.,3.,4.,5.,6.])
    a=s.project(p)
    for j in range(2):assert np.allclose(a["uv"][j],project(a["points"],cam,j))
    for k in range(6):
        e=db.I[k]*.0001
        r,t=s.project(p-e),s.project(p+e)
        for l,d in (("uv","d"),("points","J")):
            diff=(t[l]-r[l])/.0002
            assert np.max(abs(diff-a[d][...,k]))<1.e-7
    # Fixed-pixel derivative of each observed face. Select a small
    # translation that doesn't change the rounded rays.
    d=np.full((480,640),1536,np.uint16)
    fake=(None,None,d,np.full((480,640),130,np.uint8))
    J,r,_,_=db.depth(fake,a,s)
    for k in range(6):
        e=db.I[k]*1.e-5
        l=db.depth(fake,s.project(p-e),s)[1]
        h=db.depth(fake,s.project(p+e),s)[1]
        assert np.sum(abs((l-h)/2.e-5-J[:,k])<1.e-5)>.995*len(l)
    print("PASS stereo pixel and physical Jacobians for six free parameters")
if __name__=="__main__":jacobians()
