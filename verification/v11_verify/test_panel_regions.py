"""Compare the E99 monitor against the original Python and OpenCV oracle.

Only deterministic computer-generated inputs. No connection to the board, disk
photos, scene dimensions or any of the closed test sets.
"""
import argparse
import time
import zlib
from types import SimpleNamespace
import bringup as original
from dev_pixels import np,cv2
from geometry_v11 import support_profile as support
from geometry_v11.quality import panel_regions as fast,cloud_profile as xyz
from udp_contest_v9 import DTYPE,reliable
from concurrent.futures import ThreadPoolExecutor

P=dict(FB_MM_Q4=1191023,CX_INT=318,CY_INT=243,FX_INT=613,FY_INT=615)
CAM=dict(fx=613.,fy=613.,baseline_mm=30.4,cx=318.,cy=243.,d_cx=0.)
CONSTANTS=xyz.coefficients(CAM)


def require(condition,label):
    if not condition:raise AssertionError(label)


class Synthetic:
    wire=SimpleNamespace(epoch=99,constants=CONSTANTS)
    p=P
    def identity(self,f):
        require(f["synthetic"] and f["crc32"]==zlib.crc32(f["raw"]),"fixture changed")
    def sample(self,f,x,y):
        q=int(f["disp_q"][y,x])
        return dict(z_mm=P["FB_MM_Q4"]/q) if 0<q<6144 else {}


def make(index,kind):
    rng=np.random.default_rng(470000+index)
    data=np.zeros((480,640),dtype=DTYPE)
    q,c=data["disp_q"],data["conf"]
    a,b=data["raw_left"],data["raw_right"]
    if kind==0:
        q.fill(65535 if index%2 else 0)
    elif kind==1:
        q.fill(int(rng.choice([63,64,128,992,1991,6080,6081,6143])))
        c.fill(194)
    elif kind==2:
        q[:]=rng.choice(np.asarray([0,1,63,64,128,1024,1985,6080,6130,65535],dtype="u2"),q.shape)
        c[:]=rng.integers(0,256,q.shape,dtype="u1")
    elif kind==3:
        # Six equal, admitted regions, plus fragments that must not
        # contribute anything to the top-four CRC.
        q.fill(1000);c.fill(194)
        for y in (15,70):
            for x in (161,240,450):q[y:y+22,x:x+22]=1300
        q[125:151,158:187]=1700
        q[200:207,196:265]=1380
        q[230:265,300:305]=1600
    elif kind==4:
        q.fill(64);c.fill(130)
        q[8:471,159:482]=6000
        q[8:9,159:482]=64
        for x in (98,482):c[:,x:x+61]=0
        c[:,:159]=0;c[:,482:]=0;c[:9]=0;c[471:]=0
    elif kind==5:
        # No rail support and a maximally fragmented foreground.
        q.fill(350)
        c[::2,::2]=130;c[1::2,1::2]=130
        c[:,96:160]=0;c[:,480:545]=0
    elif kind==6:
        # Margins just above and below the per-sector 24-sample threshold.
        for sector in range(5):
            q[28,sector*128+3:sector*128+26+sector]=((P["FB_MM_Q4"]+599)//600)-sector
            c[28,:]=130
    elif kind==7:
        q.fill(799);c.fill(194)
        for pos in (128,512):
            x=np.arange(pos-30,pos+31,4)
            c[:,x]=0
            take=5+index%12
            c[:,x[:take]]=194
            q[:,x[:take]]=rng.integers(770,833,(480,take),dtype="u2")
        q[:,240:425]=rng.integers(800,906,(480,185),dtype="u2")
    else:
        q[:]=rng.integers(721,732,(480,640),dtype="u2")
        c.fill(194)
        for _ in range(30):
            x,y=rng.integers(0,552),rng.integers(0,382)
            v,u=rng.integers(1,98),rng.integers(1,84)
            q[y:y+v,x:x+u]=int(rng.choice([0,64,850,1300,2300,6080,65535]))
            c[y:y+v,x:x+u]=int(rng.choice([0,2,18,66,130,146,194]))
        unknown=rng.random(q.shape)<.03
        q[unknown]=65535;c[unknown]=0
    if index%6==0:
        a.fill(59);b.fill(59)
    elif index%6==1:
        a.fill(164);b.fill(60)
    elif index%6 in (2,3):
        a.fill(90);b.fill(93)
        a[48:50,64:86]=248
        shift=5 if index%6==2 else 6
        b[48+shift:50+shift,554:576]=255
    else:
        a[:]=rng.integers(0,256,a.shape,dtype="u1")
        b[:]=rng.integers(0,256,a.shape,dtype="u1")
    c&=254
    c|=support.reference(q,c).astype("u1")
    raw=data.tobytes()
    pixels=np.frombuffer(raw,DTYPE).reshape(q.shape)
    cloud=xyz.reference(q,c,CONSTANTS)
    points=cloud.tobytes()
    filtered=np.where(reliable(q,c),q,0)
    peak=int(np.argmax(filtered))
    cert=dict(tick=10000+index,loc_ok=True,loc_error=False,found=False,alert_ticks=43000,
              max_x=peak%640,max_y=peak//640,max_q=int(filtered.flat[peak]),sectors=[0]*5,global_alert=0)
    cert.update(dict.fromkeys(("x0","x1","y0","y1","x_mm","y_mm","z_mm"),0))
    return dict(synthetic=True,frame_id=index,raw=raw,certificate=cert,crc32=zlib.crc32(raw),
                xyz8=points,xyz_count=int(np.count_nonzero(cloud["slot"]!=255)),xyz_crc=zlib.crc32(points),
                **{k:pixels[k] for k in DTYPE.names})


def payload(row):
    return {k:v for k,v in row.items() if k!="ms"}


def equal(ref,actual,i):
    if payload(ref)!=payload(actual):
        key=next(k for k,v in payload(ref).items() if v!=actual[k])
        raise AssertionError((i,key,ref[key],actual[key]))


def run(n):
    if not 16<=n<=256:raise ValueError("16..256 frames")
    cv2.setNumThreads(1)
    fast.build()
    fn=fast.library()
    g=Synthetic()
    pairs=[]
    timings=[]
    t=time.perf_counter()
    for i in range(n):
        f=make(i,i%12)
        ref=original.witness(g,f)
        got=fast.inspect(fn,g,f)
        equal(ref,got,i)
        cert=f["certificate"]
        cert.update(global_alert=ref["alert"][0],sectors=ref["alert"][1],found=bool(ref["proposal"]))
        if ref["proposal"]:cert.update(ref["proposal"])
        clean=fast.inspect(fn,g,f)
        require(not clean["errors"],("check complete observation",i))
        if i<10:pairs.append((f,clean))
        timings.append((ref["ms"],got["ms"]))
        if i==3:
            require(ref["ref"]["hits"]==15 and ref["ref"]["admissible"]==6
                    and ref["proposal"]["x0"]==161,"lost equal-size component")
    with ThreadPoolExecutor(3) as pool:
        jobs=[(r,pool.submit(fast.inspect,fn,g,f)) for _ in range(4) for f,r in pairs]
        for i,(ref,job) in enumerate(jobs):equal(ref,job.result(),i)
    broken=bytearray(pairs[0][0]["raw"])
    for reason,image in (("axis",b"\x00"*6+b"\x01"),("reserved",b"\x00"*4+b"\x00\x18\x00")):
        broken[:7]=image
        try:fast.regions(fn,bytes(broken),P)
        except ValueError as error:require(reason in str(error),reason)
        else:raise AssertionError("accepted "+reason)
    f=pairs[3][0]
    f["certificate"].update(loc_error=True,alert_ticks=0,global_alert=99)
    f["xyz_crc"]^=1
    bad=fast.inspect(fn,g,f)
    equal(original.witness(g,f),bad,"fault")
    require(set(bad["errors"])=={"FPGA_coordinates","sector","alert_late","xyz8"},"silent fault")
    print("PASS original and fast audit",n,"frames,",len(jobs),"parallel readers, 2 invalid inputs, 4 injected faults")
    for i,label in enumerate(("Python","panel")):
        print(label,"ms [p50,p95,max]",np.round(np.percentile(np.array(timings)[:,i],[50,95,100]),3))
    print("generated only, CPU time includes other applications, elapsed",round(time.perf_counter()-t,2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--frames",type=int,default=48)
    run(p.parse_args().frames)
