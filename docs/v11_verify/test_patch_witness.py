"""Designed front-plane controls without a floor. Geometry checks, no metrology truth."""
import zlib
from dev_pixels import np,cv2,require
from geometry_v11 import measure
from geometry_v11.quality import cloud_profile as xyz
from geometry_v11.studio import surface_stage as stage,patch_witness as local

CAM=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=0.)


def scene(d,j,mode):
    rng=np.random.default_rng(114311+j+777*d)
    y=136+j*42
    x=224+j*53
    region=np.s_[y-44:y+45,x-64:x+65]
    tex=cv2.GaussianBlur(rng.integers(0,256,(480,640),dtype="u1"),(5,5),.9).astype("f")
    left=np.clip(tex*(.47 if j%2 else 1.)+12.,5.,245.).astype("u1")
    right=(.78*np.roll(left,-d,axis=1)+14.).astype("u1")
    q=np.full(left.shape,d*32,"u2")
    c=np.full_like(left,195)
    q[region]=64*d
    if mode=="partial":
        c[y-4:y+5,x-5:x+6]=194
    if mode=="unbounded":q.fill(d*64)
    if mode=="wrong":right=rng.integers(10,250,left.shape,dtype="u1")
    if mode=="occluded":
        q[:,x-11:x+12]=d*100
    if mode=="flat":left.fill(129);right.fill(127)
    if mode=="missing_axis":c.fill(194)
    block=xyz.reference(q,c,xyz.coefficients(CAM)).tobytes()
    seed=dict(x0=x-34,x1=x+34,y0=y-22,y1=y+22,z_mm=18000./d)
    return (left,right,q,c),seed,block


def tests():
    good=bad=0
    for d in (36,18,9,6):
        for j in range(4):
            for mode in ("base","partial","wrong","occluded","flat","unbounded","missing_axis"):
                data,seed,block=scene(d,j,mode)
                if mode in ("base","partial"):
                    item=local.observe(data,CAM,block,seed)
                    rec=item["record"]
                    require(rec["xyz_mm"][2]==18000./d and rec["q6"]==64*d,"plane")
                    require(rec["flags"]==195 and rec["right"][0]==rec["uv"][0]-d,"evidence")
                    good+=1
                else:
                    try:local.observe(data,CAM,block,seed)
                    except measure.NUMERIC:bad+=1
                    else:raise AssertionError(("accepted negative",mode,j,d))
    unit=stage.Marker()
    unit.enabled=False
    data,seed,block=scene(18,0,"base")
    active=set()
    for j in range(15):
        tick=j*900000
        f=dict(xyz8=block,xyz_crc=zlib.crc32(block),cfg_epoch=99,frame_id=j,crc32=11,
               certificate=dict(tick=tick),calib_id=777,generation=1)
        m=dict(frame=measure.identity(f),hw=seed if j!=11 else None,live=True,origin="hardware",
            rx_generation=1 if j<3 else 2,dt=0.,dark=j==7,dim=False,loc_ok=True,
            loc_error=False,confidence_layout="axes_r4_q6_v11",cam=CAM)
        v=unit.update(f,m,{},data)
        if v["available"]:
            require(v["source"]=="patch" and v["token"]==m["frame"],"real-time token")
            active.add(j)
    require(active=={2,5,6,10,12,13,14},"continuity "+str(active))
    print("PASS",good,"measured sites",bad,"rejections plus missing proposal, dark and reset")


if __name__=="__main__":
    cv2.setNumThreads(1)
    tests()
