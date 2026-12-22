"""Synthetic-only unit, counterexample, and optional ephemeral browser smoke test."""
from bringup import witness, check, mg, np, time, Counter, reliable, Path, json, threading, Parser
from test_metric_scene_v10 import config, synthetic, Feed
from region_wire_test import coded
from workcell_overlay_v10 import rebind
from geometry_v11 import dashboard as dash, measure as m
from contest_record_v9 import receipt
from copy import deepcopy
from http.client import HTTPConnection
import argparse, sys, struct, os, subprocess


def compose(cam,q,c,l,r):
    fg=mg.desk_strip_v10.foreground(q,c)[0]
    qi=np.where(fg,q,np.uint16(0))
    p=mg.proposal(mg.workcell_v10.admitted(qi)[0],cam.p)
    f=synthetic(cam,q,c,(l,r),p,mg.sectors(q,c,cam.p))
    valid=reliable(q,c)
    best=np.where(valid,q,0)
    y,x=map(int,np.unravel_index(best.argmax(),q.shape))
    f["certificate"].update(max_q=int(best[y,x]),max_x=x,max_y=y,excluded=int((~valid).sum()),
        invalid=int(((q<1)|(q>=6144)).sum()),skew_lines=.125,commit_ms=33.45,location_ms=33.44,
        alert_ms=31.2,dt_cyc=200,line_l=1829)
    f.update(seconds=time.perf_counter(),generation=0,dline=0)
    return f


def numeric(cam):
    q=np.full((480,640),950,"u2")
    q[128:288,220:360]=1500
    c=np.full(q.shape,130,"u1")
    l,r=np.full((2,480,640),115,"u1")
    f=compose(cam,q,c,l,r)
    x=witness(cam,f)
    assert x["errors"]==[] and x["proposal"]==cam.check(f)["proposal"]
    assert x["ref"]["fg"]==140*160 and x["proposal"]["z_mm"]==760
    assert np.isclose(x["center"]["z_mm"],760.32)
    for attr,what in (("x_mm",-999),("sectors",[0]*5),("found",False),("alert_ticks",1350001)):
        assert witness(cam,dict(f,certificate=dict(f["certificate"],**{attr:what})))["errors"]
    for wrong in (dict(f,disp_q=f["disp_q"].copy()),dict(f,cfg_epoch=89),dict(f,calib_id=0)):
        try:witness(cam,wrong)
        except ValueError:continue
        raise AssertionError("stale calibration or detached Q6 accepted")
    print("PASS E92 shape, Q6 units, invalid metadata and forged CCL/alert")


def panels(cam):
    # A printed rectangle on a single fronto-parallel surface cannot prove a volume.
    q=np.full((480,640),950,"u2")
    q[128:288,220:360]=1500
    left,right=np.full((2,480,640),95,"u1")
    left[128:288,220:360]=220
    right[128:288,197:337]=220
    conf=np.full_like(left,130)
    f=compose(cam,q,conf,left,right)
    result=m.solve(f,cam,"panels")
    assert not result.get("box") and result["reason"]=="no_second_face"
    a=result["panel"]["observed_extent"]
    assert np.max(abs(np.asarray(a)/[179.2,204.8]-1))<.002
    assert result["panel"]["edges"]==4 and not result["surface"]["found"]
    # Diagonal, two-camera, non-identity LUT. Only analytic coordinates here.
    from field_optics import project,undo
    y,x=np.mgrid[:31,:41]
    nodes=np.stack([256*x+3*y,256*y+x-5,256*x-5*y+1,256*y+4*x],axis=-1).astype("<i2")
    src=np.random.default_rng(91).uniform([18.,18.],[622.,462.],(256,2))
    for i in range(2):
        u=project(nodes[:,:,2*i:2*i+2]/16.,src)
        got,ok=undo(nodes.tobytes(),i,u)
        assert np.all(ok) and np.max(abs(got-src))<.001
    print("PASS unknown thickness, single panel, two-eye grid inverse")


def records(cam):
    rows,samples,packets=[],[],[]
    parser=Parser()
    ref=dict(fg=150,components=15,largest=50,crc=0x39a54da5,hits=15,support_rows=45)
    for i in range(122):
        key=(i-64)&0xffffffff
        ts=i*899517
        rows.append(dict(frame_id=key,crc32=i,certificate=dict(tick=ts,loc_ok=True,loc_error=False,found=False,
            invalid=28000,excluded=46000,skew_lines=.05,line_l=1829,dt_cyc=95,
            location_ms=33.,commit_ms=33.5,alert_ms=31.,global_alert=2)))
        p=struct.pack("<HI",0x4da5,key)+struct.pack("<IHHBB",0xcf803d40,1010,5060,8,2)
        p=coded(p+struct.pack("<IBB",150,129,193))
        body=ref["crc"]<<64|50<<44|150<<24|15<<4|15
        q=coded(struct.pack("<HI",0x4ea5,key)+body.to_bytes(12,"little")+struct.pack("<HBB",92,96,209))
        packets.extend(parser.push(p+q))
        samples.append(dict(pair=key,tick=ts,crc32=i,ref=dict(ref),errors=[],center={},ms=22.,
            probe=dict(frame=key,fg=150,loc_error=False,mean_l=1010,mean_r=5060,clip_l=8,clip_r=2)))
    args=(dict(epoch=92),rows,samples,packets,dict(parser.counters),[],
          dict(counts=dict(complete=122),validated=122,failure="",elapsed=4.07,spool=dict(recoveries=0)))
    proof=check(*args)
    assert proof["hardware_matches"] and proof["continuous"] and proof["matched"]==122
    for bad in ("FG","CRC","GAP","STALE","LIGHT","FLAG","SERIAL","DUP","EPOCH","DROP"):
        v=deepcopy(args)
        if bad=="FG":v[2][4]["ref"]["fg"]+=1
        if bad=="CRC":v[6]["counts"]["crc"]=1
        if bad=="GAP":v[3].pop()
        if bad=="STALE":v[2][9]["tick"]+=1
        if bad=="LIGHT":v[2][12]["probe"]["mean_l"]-=1
        if bad=="FLAG":v[3][13]["ok"]=False
        if bad=="SERIAL":v[4]["crc_error"]=1
        if bad=="DUP":v[3].append(v[3][-1])
        if bad=="EPOCH":v[3][19]["epoch"]=89
        if bad=="DROP":v[2].pop(0)
        assert not check(*v)["hardware_matches"],bad
    print("PASS frame-ID wrap and independent witnesses, 10 negative controls")


class Synthetic:
    failure=""
    closed=False
    def __init__(self,f):
        self.f=f
        self.gen=3
        self.stale=False
    def read(self,now):
        return self.gen,() if self.stale else (dict(self.f,seconds=now),),30.,dict(complete=1)


def burst(cam):
    from geometry_v11 import stationary
    s=Feed()
    f=compose(cam,s.q,s.conf,*s.pair)
    frames=[dict(f,frame_id=(i-3)&0xffffffff,
                 certificate=dict(f["certificate"],tick=(i*899517-2000000)&0xffffffffffffffff))
            for i in range(8)]
    fused,aux=stationary.consensus(frames,cam)
    mask=reliable(s.q,s.conf)
    assert np.array_equal(fused[2][mask],s.q[mask])
    assert aux["retained"]==1.
    for row,reason in [(dict(frames[-1],cfg_epoch=89),"profile_change"),
                      (dict(frames[-1],frame_id=4000),"discontinuity"),
                      (dict(frames[-1],generation=1),"profile_change")]:
        try:stationary.order([*frames[:-1],row])
        except ValueError as exc:assert str(exc)==reason
        else:raise AssertionError("burst discontinuity ignored")
    moved=np.roll(s.pair[0],22,axis=1)
    change=compose(cam,s.q,s.conf,moved,s.pair[1])
    change.update(frame_id=frames[-1]["frame_id"],certificate=frames[-1]["certificate"])
    reject=stationary.compare([*frames[:-1],change],cam)
    assert reject["state"]=="rejected" and "motion" in reject["reason"]
    print("PASS eight-pair Q6, motion veto, frame and tick wrap, generation mismatch")


def web(cam,browser):
    s=Feed()
    # Exercise all three confidence tiers in the synthetic browser fixture.
    # Keep the independent geometry flags, CRC and hardware certificate paired.
    c=s.conf.copy()
    c&=np.uint8(63)
    c[:,1::3]|=np.uint8(64)
    c[:,2::3]|=np.uint8(192)
    f=compose(cam,s.q,c,*s.pair)
    fast=m.solve(f,cam,"fast")
    rigid=m.solve(f,cam,"rigid")
    assert fast["surface"]["found"] and rigid["surface"]["found"]
    model=rigid["box"]
    assert max(abs(np.array(model["dims"])/[168,87,96]-1))<.01
    assert abs(model["xyz"][2]-570)<1
    assert len(model["left"])==8
    for change in ("corners","dims","xyz"):
        bad=deepcopy(model)
        if change=="corners":bad["corners"][3][0]+=15.
        else:bad[change][0]+=15.
        try:m.geometry(bad["dims"],bad["corners"],m.camera(cam),bad["xyz"])
        except ValueError:continue
        raise AssertionError("mixed model")
    a=dash.scene(f)
    assert dash.compatible(a,a)
    b=[v.copy() for v in a]
    b[1][:]=0
    assert not dash.compatible(a,b)
    now=time.perf_counter()
    f["seconds"]=now
    class FrozenReply(dash.Pipeline):
        # Repeat precisely one artificial exposure. Previous timer writes
        # could put the model timestamp *after* the current receiver read
        # between get() and eligible(), spuriously invalidating /rigid.
        serial=threading.Lock()
        def get(self,*args,**kwargs):
            with self.serial:
                f["seconds"]=time.perf_counter()
                return super().get(*args,**kwargs)
    p=FrozenReply(Synthetic(f),cam)
    p.hz=30.
    shot=(3,f,rigid,a)
    assert dash.eligible(shot,f,3,now)
    assert not dash.eligible(shot,f,4,now)
    assert not dash.eligible(shot,f,3,now+8)
    assert not dash.eligible((3,f,dict(rigid,frame={}),a),f,3,now)
    for r in (fast,rigid):
        r["host_ms"]=r["ms"]
        p.last[r["method"]]=(3,f,r,a)
    with dash.Server(p,0) as server:
        # The UI smoke fixture is explicitly marked, including in local screenshots.
        ui,mime=server.assets["/"]
        ui=ui.replace(b"<body>",b'<body data-test="fixture">').replace(
            "实测标定 · 尺寸精度待实物核验".encode(),"合成输入 · 仅供界面测试".encode())
        server.assets["/"]=(ui,mime)
        t=threading.Thread(target=server.serve_forever,daemon=True)
        t.start()
        try:
            h=HTTPConnection("127.0.0.1",server.server_port,timeout=5)
            def get(url,code=200,headers=None):
                h.request("GET",url,headers={"X-OmniStereo":"osc9-v11"} if headers is None else headers)
                r=h.getresponse()
                assert r.status==code and r.getheader("Cache-Control")=="no-store"
                return r.read()
            get("/live",403,{})
            get("/live",403,{"X-OmniStereo":"osc9-v11","Host":"example.invalid"})
            get("/live",403,{"X-OmniStereo":"osc9-v11","Sec-Fetch-Site":"cross-site"})
            get("/../active_optical.json",404)
            assert b"OmniStereo" in get("/")
            pkt=get("/rigid")
            n=struct.unpack_from("<I",pkt)[0]
            meta=json.loads(pkt[4:4+n])
            assert meta["shots"]["rigid"]["key"]==meta["key"] and pkt[4+n:]==f["raw"]
            assert not get("/live?after="+meta["key"],204)
            p.rx.stale=True
            assert not json.loads(get("/live"))["live"]
            assert not json.loads(get("/rigid"))["live"]
            p.rx.stale=False
            h.close()
            if browser:
                # Never open a real endpoint or write a camera image here.
                subprocess.run(["node",Path(__file__).with_name("check_browser.cjs"),
                                server.origin,"--synthetic"],check=True,timeout=65)
        finally:server.shutdown()
    print("PASS rigid cuboid, bad geometry, scene change, stale frames, closed HTTP contract")


if __name__=="__main__":
    args=argparse.ArgumentParser()
    args.add_argument("--browser",action="store_true")
    cal=mg.FrameGeometry(rebind(config()))
    numeric(cal)
    panels(cal)
    records(cal)
    burst(cal)
    web(cal,args.parse_args().browser)
