"""Synthetic display tests, plus an optional no-copy desk signal audit."""
import sys,contextlib,io,time,json
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[2]/"software/host_pc")]
from geometry_v10 import signal_panel as p
from geometry_v10.stream_dashboard import signed_support,gray
from udp_contest_v9 import reliable
np,cv=p.np,p.cv2
cv.setNumThreads(1)

def seed_frame():
    # Synthetic greys and texture only. No device, file or network input.
    rng=np.random.default_rng(14)
    v,u=np.mgrid[:480,:640]
    a=np.clip(120-64*np.cos(u*.022)+23*np.cos(v*.035)+rng.normal(0,2,u.shape),0,255).astype("u1")
    a[165:323,170:450]=134
    cv.line(a,(310,165),(310,322),178,4)
    cv.rectangle(a,(259,196),(364,245),46,-1)
    q=np.full(a.shape,24*64,'u2')
    q[165:323,170:450]=52*64+17
    q[:,:30]=65535
    c=np.full(a.shape,130,'u1')
    c[:,:30]=0
    c[22:115,164:417]=16
    return dict(raw_left=a,raw_right=np.roll(a,-24,axis=1),disp_q=q,conf=c,
                frame_id=4294967295,crc32=87,certificate=dict(loc_error=True),
                cfg_epoch=1,width=640,height=480,calib_id=0,frac=6,flags=13)


def check(smoke=False):
    b=seed_frame()
    copy={k:x.copy() for k,x in b.items() if isinstance(x,np.ndarray)}
    panel=p.SignalPanel()
    blank=panel.idle()
    def draw():
        return panel.draw(b,(29.8,29.1),10238,35)
    t,_=draw()
    if smoke:
        # Only this synthetic test raster can be rendered by the test CLI.
        file=Path(__file__).resolve().parents[2]/".sim_out/v10/ui_synthetic_check.png"
        if not cv.imwrite(str(file),t):raise RuntimeError("test file")
    assert blank.shape==t.shape==(744,1280,3)
    assert p.point(p.X,p.Y)==(0,0) and p.point(p.X+p.DW-1,p.Y+p.DH-1)==(639,479)
    assert p.point(p.X+p.DW,p.Y)==None
    for i in range(4):
        panel.key(ord(str(i+1)))
        panel.uv=(370,91)
        assert panel.mode==i
        for _ in range(3):
            panel.key(ord("c"))
            m,z=draw()
            assert 0<=z<=100
            if i==0:
                assert abs(z-100*signed_support(b['disp_q'],b['conf']).mean())<1.e-6
            if i<2:
                x,y=p.point(785,441)
                assert np.array_equal(m[441,785],panel.lut[b["disp_q"][y,x]])
        for key in (ord("g"),ord("g")):
            panel.key(key);draw()
        panel.key(ord("d"))
        assert panel.mode==(i+1)%4 and panel.uv is None
    assert all(np.array_equal(b[k],v) for k,v in copy.items())
    b.update(raw_left=np.full((480,640),7,"u1"),raw_right=np.full((480,640),6,"u1"),frame_id=0)
    b["conf"][:]=0
    m,z=draw()
    assert panel.counts["dark"] and not z
    p.mark(m,.11,1,False);p.mark(m,.33,1,True)
    b.update(raw_right=np.full((480,640),250,"u1"),frame_id=1)
    draw()
    assert panel.counts["saturated"] and not panel.counts["dark"]
    b["calib_id"]=17
    try:draw()
    except ValueError:pass
    else:raise AssertionError("calibration mismatch")
    print("PASS brightness, glare, Q6, four views, exact cursor, no mutation, expiry and wrong profile")


def desktop(slot):
    from desk_session import frames,CAMA
    with contextlib.redirect_stdout(io.StringIO()):
        rows=list(frames(slot))
    q=np.stack([f["disp_q"] for f in rows])
    c=np.stack([f["conf"] for f in rows])
    obs={}
    for left in ("raw_left","raw_right"):
        raw=np.stack([f[left] for f in rows])
        views=(raw,np.stack([gray(f,True) for f in raw]),np.stack([p.render_eye(f,True,p.check_signal(
              r["raw_left"],r["raw_right"])[0]) for f,r in zip(raw,rows)]))
        stats=[]
        for group in views:
            # Local temporal jitter of *preview brightness* only.
            s=group.std(axis=0)
            vals=np.percentile(group,[10,50,90])
            stats.append(dict(p10_p50_p90=vals.tolist(),jitter=float(np.median(s)),
                              saturate_pct=100*float((group==255).mean())))
        obs[left]=stats
    for n,k in (("all",q<6144),("reliable",reliable(q,c)),("supported",np.stack([signed_support(a,b) for a,b in zip(q,c)]))):
        d=abs(np.diff(q.astype("i"),axis=0))[k[1:]&k[:-1]]/64
        obs[n]=dict(coverage_pct=float(100*k.mean()),overlap=int(d.size),delta_px=float(np.median(d)) if d.size else None)
    print(json.dumps(obs))
if __name__=="__main__":
    if len(sys.argv)>2 and sys.argv[1]=="--desk":
        desktop(sys.argv[2])
    else:
        check(sys.argv[1:]==["--synthetic"])

