"""Exact oriented roof, flat print, filled Q6 and monocular controls."""
from test_desk_registration import np,cv2,geometry
from face_witness_v9 import oriented_roof,parallax
from test_contest_station import need_error


def check():
    cam=dict(fx=586.,fy=590.,cx=319.75,cy=240.25,baseline_mm=30.4,d_cx=.1875)
    n=np.array([.017,-.85,-.53]);n/=np.linalg.norm(n)
    b=556.
    q,scene=geometry(dict(plane_n=n,plane_d=b,center_table_mm=[846.,10.],yaw_rad=.6,
                         dims_xy_mm=[135.,26.5],H_mm=65.),cam)
    fx,fy,cx,cy,B,dcx=scene[-1]
    v,u=np.indices((480,640))
    p=-n*fx*B/b
    desk=p[0]*(u-cx)/fx+p[1]*(v-cy)/fy+p[2]
    c=np.full(desk.shape,2,"u1")
    d0=np.rint((desk+dcx)*64).astype("u2")
    d1=np.rint((desk*b/(b-q[5])+dcx)*64).astype("u2")
    r=oriented_roof(d1,c,q,scene,.04)
    assert r["sectors"]==4 and r["flat"]==0 and r["verified"]>=100
    need_error(lambda:oriented_roof(d0,c,q,scene,.04),"weak_roof_evidence")
    need_error(lambda:oriented_roof(d1,c|16,q,scene,.04),"sparse_roof")
    perfect={"1-3":[0.,0.],"3-7":[0.,0.]}
    a=parallax(q,scene,.15,[perfect,perfect])
    assert a["minimum_gap_on_best_axis_px"]>.5
    flat={i["edge"]:[k[1] for k in i["error_px"]] for i in a["comparisons"]}
    need_error(lambda:parallax(q,scene,.15,[perfect,flat]),"no_binocular_height")
    need_error(lambda:parallax(q,scene,.15,[perfect,{}]),"one_crease_direction")
    print("PASS physical axes, observed roof, flat desk and projected print, monocular, filled disparity controls")


if __name__=="__main__":check()
