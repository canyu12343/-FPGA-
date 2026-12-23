"""Exact planar and solid fixtures. No camera or private calibration."""
import zlib
import time
from dev_pixels import np,cv2,require
from bench_room import CAM
from geometry_v11 import measure
from geometry_v11.studio import surface_slot as selector
from geometry_v11.quality import cloud_profile as cloud


def fixture(j):
    cam = dict(CAM)
    px,py = [(212,128),(381,242),(437,343)][j//4]
    z = (503., 986., 1985., 3020.)[j%4]
    deg = (-19.+j*4.)*np.pi/180.
    h = np.array([np.cos(deg),0.,np.sin(deg)])
    v = np.array([0.,1.,0.])
    n = np.cross(h,v)
    base = z*np.array([(px-cam["cx"])/cam["fx"],(py-cam["cy"])/cam["fy"],1.])
    width = z*58./cam["fx"]
    height = z*42./cam["fy"]
    face = np.stack([base+a*width*h+b*height*v for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]])
    deep = z*.086*n
    box = np.vstack((face[[0,1,3,2]],face[[0,1,3,2]]+deep))
    q = np.zeros((480,640),np.uint16)
    c = np.zeros_like(q,dtype=np.uint8)
    y,x = np.mgrid[py-36:py+37,px-36:px+37]
    d = cam["fx"]*cam["baseline_mm"]*(n[0]*(x-cam["cx"])/cam["fx"]+n[2])/(base@n)
    q[y,x] = (d*64.).round()
    c[y,x] = 195
    # Leave holes on the optical centre, forcing an actual nearby sample.
    c[py-2:py+3,px-2:px+3] = 194
    # A distracting point must not win merely because it is close to the centre.
    q[py+3:py+7,px-4:px+5] += 140
    return (cam,q,c,face,box,base,n)


def generate(cam,q,c):
    return cloud.reference(q,c,cloud.coefficients(cam)).tobytes()


def observation(cam,q,c,face):
    cloud8 = generate(cam,q,c)
    f = dict(xyz8=cloud8,xyz_crc=zlib.crc32(cloud8),cfg_epoch=99,frame_id=7,crc32=813,
             certificate={"tick":900000},calib_id=444,generation=1)
    m = dict(frame=measure.identity(f),dark=False,dim=False,loc_ok=True,loc_error=False,dt=.1,
             live=True,origin="hardware",confidence_layout="axes_r4_q6_v11",cam=cam)
    obs = dict(stable=True,votes=4,plane=dict(corners=face.tolist()))
    return f,m,obs,(None,None,q,c)


def run():
    times,misses,points=[],0,0
    for j in range(12):
        cam,q,c,face,box,base,n=fixture(j)
        f,m,obs,data=observation(cam,q,c,face)
        solid=dict(state="live",box=dict(fresh=True,corners=box.tolist()),frame=7,crc=813,support=2)
        for active in (m,dict(m,solid=solid)):
            t=time.perf_counter()
            rp=selector.current(f,active,obs,data)
            times.append(1000.*(time.perf_counter()-t))
            require(rp["available"],str(rp))
            rec=rp["record"]
            source=np.array((box if "solid" in active else face))[rec["face"]]
            require(np.max(np.abs((source-base)@n))<1.e-7,"back face")
            u,v=rec["uv"]
            original=np.frombuffer(f["xyz8"],cloud.POINT)[rec["ordinal"]]
            require([original[k]*.25 for k in ("x","y","z")]==rec["xyz_mm"] and
                v*640+u==rec["packet"]*192+rec["slot"] and rec["flags"]==195 and
                rec["q6"]==q[v,u] and rec["q6"]>=128,"not a real sample")
            y,x=rec["right"][1],rec["right"][0]
            require(y==v and (u-x)*64==q[v,u],"wrong correspondence")
            require(abs(rec["residual_px"])<.008,"unexplained pixel")
            points+=1
            i=8*rec["ordinal"]
            for delta in (0,1,2,3,4,5,6,7):
                b=bytearray(f["xyz8"])
                b[i+delta]^=1
                bad=selector.current(dict(f,xyz8=bytes(b)),active,obs,data)
                require(not bad["available"] and bad["reason"]=="changed_cloud","CRC bypass")
                misses+=1
            # With a valid CRC but damaged metric bytes, never return wrong XYZ.
            b=bytes(b)
            bad=selector.current(dict(f,xyz8=b,xyz_crc=zlib.crc32(b)),active,obs,data)
            require(not bad["available"] and bad["reason"]=="slot_coordinate","reprojection bypass")
            misses+=1
        token=m["frame"]
        for change in (dict(frame=dict(token,tick="1")),dict(frame=dict(token,epoch=98)),
                       dict(frame=dict(token,id=6)),dict(frame=dict(token,cal=2)),
                       dict(frame=dict(token,generation=9)),dict(frame=dict(token,crc=42)),
                       dict(live=False),dict(origin="development"),dict(confidence_layout="legacy"),
                       dict(dt=2.),dict(dark=True),dict(loc_ok=False),dict(loc_error=True),
                       dict(solid=dict(solid,frame=6)),dict(solid=dict(solid,crc=12)),
                       dict(solid=dict(solid,support=1)),dict(solid=dict(solid,box={"fresh":False}))):
            result=selector.current(f,dict(m,**change),obs,data)
            require(not result["available"],"old surface")
            misses+=1
        for bad in (dict(stable=False),dict(votes=2),dict(plane=None)):
            require(not selector.current(f,m,dict(obs,**bad),data)["available"],"unverified plane")
            misses+=1
        for q2,c2 in ((q,c&254),(q+128,c),(q,np.where(np.indices(q.shape)[1]<base[0]*cam["fx"]/base[2]+cam["cx"],c,0).astype("u1"))):
            fb,mb,ob,db=observation(cam,q2,c2,face)
            require(not selector.current(fb,mb,ob,db)["available"],"unsupported record")
            misses+=1
    print("PASS actual slot in",points,"face and solid cases,",misses,"refusals, median and p95 ms",
          np.round(np.percentile(times,[50,95]),3))


if __name__=="__main__":
    cv2.setNumThreads(1)
    run()
