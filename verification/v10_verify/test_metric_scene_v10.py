"""Independent engineering checks of calibrated geometry. No hardware input."""
from test_box_pair_v10 import app,Feed,np,scene
from geometry_v10 import metric_scene_v10 as geom
from test_physical_profile_v10 import fixture,example,throws
from udp_contest_v9 import DTYPE,reliable
import zlib,json,time
def config():
    _,p=fixture(example()[-1])
    c=p["camera"]
    c.update(fx=594.,fy=594.,cx=320.,cy=240.,d_cx=0.,baseline_mm=30.)
    p["params"].update(FX_INT=594,FY_INT=594,CX_INT=320,CY_INT=240,FB_MM_Q4=1140480)
    return p

def synthetic(cal,q,c,eyes,box,vote):
    sample=np.zeros((480,640),DTYPE)
    sample["left"]=sample["raw_left"]=eyes[0]
    sample["right"]=sample["raw_right"]=eyes[1]
    sample["disp_q"]=q;sample["conf"]=c
    blob=sample.tobytes()
    view=np.frombuffer(blob,DTYPE).reshape(480,640)
    cert=dict(loc_ok=True,loc_error=False,alert_ticks=12345,global_alert=vote[0],sectors=vote[1],
              tick=4321,found=bool(box),**(box or dict.fromkeys(("x0","y0","x1","y1","x_mm","y_mm","z_mm"),0)))
    return dict(frame_id=1,cfg_epoch=cal.wire.epoch,calib_id=cal.wire.calib_id,flags=cal.wire.flags|1,frac=6,
           width=640,height=480,crc32=zlib.crc32(blob),raw=blob,certificate=cert,**{k:view[k] for k in DTYPE.names})

def test():
    p=config();cam=geom.FrameGeometry(p)
    for bad in (dict(mode="diagnostic"),dict(epoch=89),dict(wire_id=0),dict(internal_id=0xfade0001)):
        throws(geom.FrameGeometry,dict(p,**bad))
    q=np.zeros((480,640),np.uint16);c=np.zeros(q.shape,np.uint8)
    l,r=np.zeros((2,480,640),'u1')
    f=synthetic(cam,q,c,(l,r),None,(3,[0]*5))
    assert cam.check(f)['proposal'] is None
    assert cam.sample(f,10,10)['reason']=='invalid'
    assert cam.inspect(f)['box'] is None
    # 128 x 64 points at 1200 mm, with an integer-truncated centroid.
    q[96:160,128:256]=951;c[96:160,128:256]=130
    z=1140480//951
    expected=dict(x0=128,y0=96,x1=255,y1=159,x_mm=-(129*z//594),y_mm=-(113*z//594),z_mm=z)
    f=synthetic(cam,q,c,(l,r),expected,(1,[0,1,0,0,0]))
    assert cam.check(f)['proposal']==expected
    pos=cam.sample(f,200,110)
    assert np.isclose(pos["z_mm"],1140480/951) and pos["x_mm"]<0 and pos["y_mm"]<0
    throws(cam.check,dict(f,disp_q=f['disp_q'].copy()))
    throws(cam.sample,dict(f,cfg_epoch=89),200,110)
    for bad in (dict(alert_ticks=1350001),dict(global_alert=0),dict(y_mm=10),dict(found=False),
                dict(sectors=[1,0,0,0,0]),dict(loc_error=True)):
        throws(cam.check,dict(f,certificate=dict(f["certificate"],**bad)))
    q.fill(0);c.fill(130)
    q[20,400:424]=1901
    assert geom.sectors(q,c,cam.p)==(2,[0,0,0,2,0])
    c[20,400]=146
    assert geom.sectors(q,c,cam.p)==(3,[0,0,0,0,0])
    s=Feed()
    face,why=geom.box.detect(s.g,*s.eyes,cam=cam.lens,full=(*s.pair,s.q,s.conf))
    assert why=="supported" and face["static"]
    fit=cam.measure(face,s.g)
    truth=[168,87,96,168*87*96]
    got=[fit[k] for k in ("L_mm","W_mm","H_mm","V_mm3")]
    err=abs(np.array(got)/truth-1)*100
    print("SYNTHETIC GEOMETRY ONLY",np.round(got,3),"errors %",np.round(err,3))
    assert max(err)<3 and np.linalg.norm(np.array(fit["center_mm"])-[0,0,570])<4
    assert not fit['accuracy_verified']
    throws(cam.measure,dict(face,static=False),s.g)
    throws(cam.measure,dict(face,side=None),s.g)
    throws(cam.measure,dict(face,optics={}),s.g)
    throws(cam.measure,face,np.zeros_like(s.g))
    print("PASS calibrated pixel, component and alert consistency, box scale and strict negative controls")
if __name__=='__main__':test()
