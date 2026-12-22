"""Synthetic controls for independent two-eye horizontal triplets. No camera."""
from hallway_replay import np,require
from geometry_v11 import panels as p,field_triplet as tri
from unittest.mock import patch


def scene(angle,roll=0.):
    cam=dict(fx=612.,fy=612.,cx=317.,cy=224.,d_cx=.3,baseline_mm=30.)
    n=np.array([0.,-.85,-np.sqrt(1-.85**2)])
    h=345.
    forward=np.array([0.,n[2],-n[1]])
    x=np.array([1.,0.,0.])
    t=np.deg2rad(angle)
    u=x*np.cos(t)+forward*np.sin(t)
    w=np.cross(n,u)
    origin=forward*470.-n*h-u*90.
    pts=np.array([[origin,origin+u*180.],
                  [origin+n*84.,origin+n*84.+u*180.],
                  [origin+n*84.+w*70.,origin+n*84.+w*70.+u*180.]])
    c,s=np.cos(np.deg2rad(roll)),np.sin(np.deg2rad(roll))
    R=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    n=R@n
    pts=pts@R.T
    return n,h,cam,[p.project(pts,cam,eye) for eye in range(2)]


def test():
    images=[np.zeros((480,640),"u1")]*2
    for angle,roll in ((-23.,0.),(0.,0.),(25.,0.),(15.,-5.),(-15.,4.)):
        n,h,cam,lines=scene(angle,roll)
        for eye,l in enumerate(lines):
            seg=tri.segments(l,n,h,cam,eye,images[0].shape)
            pts=list(tri.from_segments(seg,n,h,cam,eye))
            require(len(pts)==1,"unique geometry")
        with patch.object(tri,"observed",side_effect=lines):
            outputs=list(tri.hypotheses(images,n,h,cam))
            require(len(outputs)==1 and np.allclose(outputs[0][0]["dims"],[180.,70.,84.]),"scale or axes")
            box=outputs[0][0]
            require(box["accuracy_verified"] is False and outputs[0][1]<1.e-4,"independent agreement")
        corrupted=lines[1]+[14.,0.]
        with patch.object(tri,"observed",side_effect=[lines[0],corrupted]):
            require(not list(tri.hypotheses(images,n,h,cam)),"wrong cross-view geometry")
        frames=[dict(disp_q=np.full((480,640),1200,"<u2"),conf=np.zeros((480,640),"u1"))]*8
        try:tri.witness(box["corners"],frames,cam,n)
        except ValueError:pass
        else:raise AssertionError("missing hardware support")
    print("PASS analytical stereo line triplets, mirrored headings, cross-view shift and missing native support")


if __name__=="__main__":test()
