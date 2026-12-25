"""Paired optical control, local plane, repeated Q6 and index audit."""
from dev_pixels import np,cv2,require
from geometry_v11 import field_corner as fc,panels,measure
from geometry_v11.quality import floor_mark as mark,metric_floor as mf
from test_metric_floor import setup
from bench_room import CAM
from mark_bench import verify


def scene(j):
    cam=dict(CAM,d_cx=(-.80 if j%2 else .54),fy=601.+j)
    c=setup(cam,[27.,17.,13.,11.][j%4],-.7,370.)
    z=[534.,985.,1998.,2908.][j%4]
    x=214+(j//4)*96
    # The point is supported on a visible, finite 2-D patch. Its true
    # range is set independently of the recovered plane or ray estimate.
    y=int(round(cam["cy"]+cam["fy"]*((310./z+c.c.n[2]+c.c.n[0]*(x-cam["cx"])/cam["fx"])/(-c.c.n[1]))))
    y=int(np.clip(y,60,407))
    a=np.zeros((480,640),"f")
    b=np.zeros_like(a)
    radius=(43,37,24,17)[j%4]
    row=slice(y-radius,y+radius)
    col=slice(x-radius,x+radius)
    d=cam["fx"]*cam["baseline_mm"]/z+cam["d_cx"]
    a[row,col]=40.
    b[row,x-radius-int(np.ceil(d)):x+radius-int(d)]=32.
    valid=a==a
    empty=mf.Blank(c,(a,b),(valid,valid),dict(noise=[2.,2.]))
    f=np.zeros((8,480,640),dtype=[("disp_q","u2"),("conf","u1")])
    f["disp_q"][:,row,col]=np.uint16(round(d*64))
    f["conf"][:,row,col]=194
    return empty,f,z


def rejected(blank,frames):
    obs=fc.observed(frames)
    try:mark.point(blank,obs,frames)
    except measure.NUMERIC:return
    raise AssertionError("inadmissible point")


def run():
    cv2.setNumThreads(1)
    total=0
    errors=[]
    for j in range(12):
        blank,frames,z=scene(j)
        cam=blank.floor.c.cam
        obs=fc.observed(frames)
        p=mark.point(blank,obs,frames)
        verify(frames,cam,dict(accepted=True,point=p))
        delta=abs(p["xyz_mm"][2]-z)
        errors.append(delta)
        limit=z*(1/128)/(cam["fx"]*cam["baseline_mm"]/z-1/128)
        require(delta<=limit+1.e-7,"depth quantization")
        x,y=p["uv"]
        b=frames.copy()
        b["disp_q"][:,y-5:y+6,x-5:x+6]+=40
        second=mark.point(blank,fc.observed(b),b)
        require(second["q6"]==p["q6"] and second["uv"]!=p["uv"],"11x11 contaminant")
        a0,a1=blank.delta
        ok=blank.valid[0]
        for a,b,v in [(a0,a1*0,ok),(a0*0,a1,ok),(a0,a1,~ok)]:
            rejected(mf.Blank(blank.floor,(a,b),(ok,v),blank.metrics),frames)
            total+=1
        for key in range(4):
            f=frames.copy()
            if key==0:f["conf"][4:]=0
            if key==1:f["conf"][[0,1,2,4,5]]=0
            if key==2:
                truth=blank.floor.pred+cam["d_cx"]
                f["disp_q"][:]=np.rint(truth.clip(0,94)*64).astype("u2")
            if key==3:f["conf"][:]=210
            rejected(blank,f)
            total+=1
        # Two comparable changes must not be turned into one "centre".
        both=np.zeros_like(a0,dtype=bool)
        both[120:152,140:172]=True
        both[140:172,360:392]=True
        try:mark.cluster(np.full_like(both,640,dtype="u2"),both)
        except ValueError as e:
            require(str(e)=="competing_changes","rejection reason")
            total+=1
        else:raise AssertionError("two targets")
    print("PASS 12 physical-ray fixtures, 12 central contaminants,",total,
          "rejections, max synthetic quantization mm",round(max(errors),4))


if __name__=="__main__":run()
