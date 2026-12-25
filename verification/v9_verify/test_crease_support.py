"""Analytic table / elevated surface null against the original Q6 mask."""
from test_rigid_kernels import np,cv2,project_jacobian
from edge_bundle_v9 import geometry
from crease_support_v9 import roof_evidence,classify


def test():
    cam=dict(fx=586.,fy=586.,cx=320.,cy=240.,baseline_mm=30.4,d_cx=.1875)
    m=dict(plane_n=[0.,-.8,-.6],plane_d=640.,center_table_mm=[800.,0.],yaw_rad=.3,dims_xy_mm=[140.,92.],H_mm=80.)
    q,scene=geometry(m,cam)
    n,b,axes,c=scene
    y,x=np.indices((480,640))
    desk=586*30.4*(.8*(y-240)/586+.6)/640
    roof=desk*640/560
    encode=lambda a:np.rint(64*(a+cam["d_cx"])).astype("u2")
    conf=np.full(y.shape,2,"u1")
    v=roof_evidence(encode(roof),conf,q,scene,.04)
    assert v["sectors"]==4 and v["verified"]==v["measured"]
    for field,flags in ((desk,conf),(roof,conf|16),(roof,conf*0),(np.where(x>=320,roof,desk),conf)):
        try:roof_evidence(encode(field),flags,q,scene,.04)
        except ValueError:pass
        else:raise AssertionError("desk / filled / one-sided support accepted")
    try:classify(np.full(y.shape,180,"u1"),q,scene,0)
    except ValueError:pass
    else:raise AssertionError("fake uniform seam")
    print("PASS analytic roof, planar print, one-sided mismatch, fill and missing seam")


if __name__=="__main__":test()
