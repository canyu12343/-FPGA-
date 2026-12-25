"""Independent limiting cases of the fixed-observation camera stress test."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from camera_envelope_v9 import np,sensitivity,extent,KEYS
from contest_geometry_v9 import box_pose

def main():
    cam=dict(zip(KEYS,(586.,590.,319.5,239.5,30.4,-.4)))
    m=dict(plane_n=[0.,-.8,-.6],plane_d=650.,center_table_mm=[790.,12.],yaw_rad=.4,
           dims_xy_mm=[35.,120.],L_mm=120.,W_mm=35.,H_mm=45.)
    model=box_pose(m,cam)
    a=extent(np.asarray([model["corners_xyz_mm"]]))
    assert np.allclose(a,[120.,35.,45.,189000.])
    z=np.zeros(6)
    assert max(sensitivity(model,cam,z)["worst_pct"])<1.e-8
    z[4]=.304
    t=sensitivity(model,cam,z)
    assert np.allclose(t["worst_pct"],[1.,1.,1.,3.0301])
    assert np.isclose(t["center_shift_mm"],model["range_mm"]*.01)
    assert np.isclose(t["negative_pct"][3],100*(.99**3-1))
    assert z[4]==.304
    u=sensitivity(model,cam)
    assert u["samples"]==64 and all(x>0 for x in u["worst_pct"])
    for d,c,e in ((dict(model,corners_px=np.zeros((8,2))),cam,z),
                  (model,dict(cam,fx=0),z),(model,cam,[0,0,0,0,0,500]),
                  (model,cam,[0,0,0,0,0,float("nan")]),(model,cam,-z)):
        try:sensitivity(d,c,e)
        except ValueError:continue
        raise AssertionError("bad camera accepted")
    print("PASS calibration sensitivity",np.round(u["worst_pct"],4))

if __name__=="__main__":main()
