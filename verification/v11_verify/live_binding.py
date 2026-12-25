"""Read-only, single-station attachment for a previously programmed E92/E93/E94/E95/E96/E97/E98/E99 application."""
from dev_pixels import ROOT, Path, WORK, RESULTS, get, store, require, dump, sha, np, cv2, json, sys, re, stamp
sys.path.insert(0,str(ROOT/"verification/v10_verify"))
from geometry_v10 import metric_input_v10 as mi, metric_scene_v10 as mg
from optical_gate import payload, timing
from scene_stage import payload as payload93
from geometry_v11 import scene
from udp_contest_v9 import CLOCK, SOURCE, reliable
from collections import Counter, deque
import os, socket, time, threading, contextlib, hashlib

ACTIVE=WORK/"active_optical.json"
PDS=ROOT/".sim_out/pds_v10"

def station_id(wired,run,root,w):
    return dict(wired=wired,run=run,receipt=w["receipt"],bit=w["sha"],grid=w["grid"],epoch=w["epoch"],
                calibration=w["profile"],wire_id=w["wire_id"],program=sha(root/"verified.json"),
                done=sha(root/"result.txt"),accuracy_verified=False)


def rebuilt_session(wired,run,root,w,d):
    # Only after the same programming, STA, identity and source checks used
    # for the lab build. Do not depend on a previously installed profile.
    guard = run.startswith(("guard30_","guard42_"))
    high_rate = run.startswith(("swift_","guard42_"))
    if guard or run.startswith(("cloud_","screen_","swift_")):
        if guard or run.startswith(("screen_","swift_")):
            if guard:
                if w.get("display_version")==17:
                    import detail_release as release
                    require(run==release.RUN and w["sha"]==release.BIT_HASH and
                            w["auditor"]==sha(Path(release.__file__)) and
                            w["routed_receipt"]==sha(d/release.design.ROUTE) and
                            w["detail_parent"]==dict(run=release.design.SOURCE,
                                  receipt=sha(timing(release.design.SOURCE))),"detail parent or bitstream")
                else:
                    import guard_panel as release
                require(w["inherited"]["scope"]=="sensor_compute_packet_only" and
                        w["display_parent"].startswith("swift_" if high_rate else "screen_"),
                        "wrong peripheral parent")
                if high_rate:
                    from swift_gate import qualify_frames
                    qualify_frames(w["sim"])
            elif run.startswith("swift_"):
                import swift_build as release
                from swift_gate import qualify_frames
                qualify_frames(w["sim"])
            else:
                import screen_build as release
                require(w["inherited"]["scope"]=="sensor_compute_packet_only","changed screen scope")
            require(len(w["display"]["checks"])==(4 if guard else 3) and
                    set(w["video_delays"])=={"FAST","SLOW"} and
                    all(min(row["pre_edge_budget_ns"],row["post_edge_budget_ns"])>0
                        for row in w["video_delays"].values()),"missing video bridge evidence")
        else:
            import portable_e99 as release
        epoch=99
        accepted=[[4,5,6,7,8]]*2+[[4,5,7,8]]*6
        if high_rate:accepted[4]=[9,10,12,13]
        require(all(len(t["points"])==len(t["accepted"]) and min(t["points"])>0
                    for t in w["sim"]["tests"]),"missing point evidence")
    elif run.startswith("axial_"):
        import portable_e98 as release
        epoch=98
        accepted=[[4,5,6,7,8]]*2+[[4,5,7,8]]*6
    else:
        import portable_e97 as release
        epoch=97
        accepted=[[4,5,6,7,8],[4,5,7,8]]
    require(d==release.project(run) and sha(d/"assembly.json")==w["sources"],"assembly changed")
    body=release.read(d/"src"/release.MAC)
    address,=re.findall(rb"48'h([0-9a-f]{12}),48'h",body)
    header,=re.findall(rb"160'h([0-9a-f]{40}),",body)
    mac=bytes.fromhex(address.decode())
    ip=socket.inet_ntoa(bytes.fromhex(header.decode())[-4:])
    rec,geom,grid=release.verify(run,ip,mac)
    require(release.sha(release.dump(rec["profile"]))==w["profile_json"] and
            rec["profile"][0]["profile_sha256"]==w["profile"] and
            release.sha(grid)==w["grid"] and geom.wire.calib_id==w["wire_id"] and
            geom.wire.epoch==w["epoch"]==epoch and not rec["measurement_verified"] and
            [t["accepted"] for t in w["sim"]["tests"]]==accepted,
            "unqualified rebuilt trial")
    if guard:
        is_panel=release.LAYOUT in rec
        require(is_panel==("layout" in w["display"]),"display type mismatch")
        if is_panel:
            require(release.evidence(d,rec)==w["display"]["layout"],"unverified panel raster")
        require(rec["mode"]==run.split("_",1)[0]+"_display" and
                rec["display_parent"]==w["display_parent"], "unbound display assembly")
    if high_rate:
        require(rec["mode"]==("guard42_display" if guard else "vga42_screen") and rec["rate"]==w["rate"] and
                rec["rate"]["dvp_hz"]==78_400_000 and rec["rate"]["clock_per_pair"]==3792*492,
                "camera clock profile mismatch")
        geom.capture_class=42
    return station_id(wired,run,root,w),geom,grid


def decode(wired):
    require(re.fullmatch(r"wired_\d{8}_\d{6}_\d{3}",wired),"SRAM session")
    root=RESULTS/wired
    require(root.resolve()==root,"session path")
    w=get(root/"verified.json")
    run=w["run"]
    axial=run.startswith("axial_")
    cloud=run.startswith("cloud_")
    screen=run.startswith("screen_")
    swift=run.startswith("swift_")
    guarded=run.startswith(("guard30_","guard42_"))
    rebuilt=guarded or swift or screen or cloud or axial or run.startswith("rebuild_")
    is97=run.startswith("resync_")
    is96=run.startswith("preview_")
    is95=run.startswith("bus_")
    is94=run.startswith("light_")
    is93=run.startswith("scene_")
    epoch,mode=(99,run.split("_",1)[0]+"_trial") if guarded else (99,"swift_trial") if swift else (99,"screen_trial") if screen else (99,"cloud_trial") if cloud else (98,"axial_trial") if axial else (97,"rebuild_trial") if rebuilt else (97,"resync_trial") if is97 else (96,"preview_trial") if is96 else (95,"bus_trial") if is95 else (94,"light_trial") if is94 else (93,"scene_trial") if is93 else (92,"optical_trial")
    require(re.fullmatch(r"(?:optical|scene|light|bus|preview|resync|rebuild|axial|cloud|screen|swift|guard30|guard42)_\d{8}_\d{6}_\d{6}_s[123]",run),"optical run")
    r=get(timing(run))
    require(w==dict({k:v for k,v in r.items() if k!="sta"},receipt=sha(timing(run))) and
            w["pass_internal"] and w["metric"] and not w["measurement_verified"] and
            w["port"]==SOURCE[1] and w["epoch"]==epoch and w["mode"]==mode and
            w["private"] and r["sta"]["internal_pass"] and r["queue"]["count"]==24,
            "not a routed optical SRAM trial")
    receipt=(root/"result.txt").read_text(encoding="utf-8-sig").strip().split()
    require(len(receipt)==3 and receipt[1:]==[run,"DONE=1"],"unconfirmed image")
    for name in ("scan","load"):
        value=(root/(name+".log")).read_text(encoding="utf-8-sig",errors="replace")
        require("cfg_scan_chain successfully" in value and not re.search(r"^E:",value,re.M)
                and len(re.findall(r"^PG2L200H\s*$",value,re.M))==1 and
                len(re.findall(r"^Cable index ",value,re.M))==1,"wrong board")
        if name=="load":
            require("cfg_program successfully" in value and "The done bit is 1" in value,"SRAM failed")
    d=PDS/run
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    require(bit.resolve()==bit and bit==Path(w["file"]) and sha(bit)==w["sha"],"SRAM image changed")
    if rebuilt:
        return rebuilt_session(wired,run,root,w,d)
    require(sha(d/("resync.json" if is97 else "preview.json" if is96 else "bus.json" if is95 else "light.json" if is94 else "scene.json" if is93 else "optic.json"))==w["sources"] and sha(d/"src/depth_profile.json")==w["profile_json"],
            "image changed")
    prop=get(d/"src/depth_profile.json")
    require(prop["profile_sha256"]==w["profile"] and prop["payload_sha256"]==w["grid"] and
            prop["wire_id"]==w["wire_id"] and prop["proof"]["kind"] in ("ipad","teammate"),
            "calibration changed")
    if is95 or is96 or is97:
        links=[("bus","light"),("light","scene"),("scene","optical")]
        if is97:
            from resync_stage import payload as make_grid
            from geometry_v11.recovery_profile import FrameGeometry
            links[0:0]=[("resync","preview"),("preview","bus")]
        elif is96:
            from preview_stage import payload as make_grid
            from geometry_v11.screen_profile import FrameGeometry
            links.insert(0,("preview","bus"))
        else:
            from bus_stage import payload as make_grid
            from geometry_v11.turnaround import FrameGeometry
        grid=make_grid(d,prop)
        parents=[]
        folder=d
        for version,ancestor in links:
            receipt=folder/(version+".json")
            require(sha(receipt)==w["ancestry"][version]["manifest"],"wrong parent table")
            parent=get(receipt)["parent"]
            require(re.fullmatch(ancestor+r"_\d{8}_\d{6}_\d{6}_s[123]",parent),"wrong epoch")
            folder=PDS/parent
            path=folder/"src/depth_profile.json"
            require(path.resolve()==path and sha(path)==w["ancestry"][version]["profile"],"wrong profile")
            parents.append(get(path))
        geom=FrameGeometry(prop,*parents)
    elif is94:
        from light_stage import payload as payload94
        from geometry_v11.highlight import FrameGeometry
        grid=payload94(d,prop)
        parent=get(d/"light.json")["parent"]
        require(re.fullmatch(r"scene_\d{8}_\d{6}_\d{6}_s[123]",parent),"E94 parent")
        a=PDS/parent
        f=a/"src/depth_profile.json"
        require(f.resolve()==f and sha(f)==w["parent_profile"] and
                sha(a/"scene.json")==w["parent_source"],"unverified E93")
        grand=get(a/"scene.json")["parent"]
        require(re.fullmatch(r"optical_\d{8}_\d{6}_\d{6}_s[123]",grand),"E94 grandparent")
        g=PDS/grand/"src/depth_profile.json"
        require(g.resolve()==g and sha(g)==w["base_profile"],"unverified E92")
        geom=FrameGeometry(prop,get(f),get(g))
    elif is93:
        grid=payload93(d,prop)
        parent=get(d/"scene.json")["parent"]
        require(re.fullmatch(r"optical_\d{8}_\d{6}_\d{6}_s[123]",parent),"scene parent")
        p=PDS/parent/"src/depth_profile.json"
        require(p.resolve()==p and sha(p)==w["parent_profile"],"parent calibration changed")
        geom=scene.FrameGeometry(prop,get(p))
    else:
        grid=payload(d,prop)
        geom=mg.FrameGeometry(prop)
    return station_id(wired,run,root,w),geom,grid

def promote(wired,folder):
    binding,_,_=decode(wired)
    path=folder/"summary.json"
    a=get(path)
    require(folder.resolve()==folder and folder.parent==RESULTS and
            re.fullmatch(r"optics_\d{8}_\d{6}_\d{6}",folder.name) and
            a["binding"]==binding and a["hardware_matches"] and a["matched"]>=120 and
            a["validated"]>=120 and a["hardware_errors"]=={},"no live hardware proof")
    temp=WORK/("candidate_"+stamp()+".json")
    store(temp,dict(binding=binding,source=folder.name,proof=sha(path)))
    os.replace(temp,ACTIVE)

def current():
    v=get(ACTIVE)
    require(re.fullmatch(r"optics_\d{8}_\d{6}_\d{6}",v["source"]),"invalid session")
    path=RESULTS/v["source"]/"summary.json"
    binding,geom,grid=decode(v["binding"]["wired"])
    a=get(path)
    require(v["binding"]==a["binding"]==binding and sha(path)==v["proof"] and a["hardware_matches"],
            "expired hardware proof")
    return binding,geom,grid

class Tap(mi.MetricDecoder):
    """A bounded in-memory audit queue, separate from the real-time viewer."""
    def __init__(self,*args):
        super().__init__(*args)
        self.fifo=deque(maxlen=5)
    def push(self,*args):
        first=self.t0 if self.current is not None else None
        f=super().push(*args)
        if f is not None:
            if first is not None:f["transport_ms"]=1000.*(f["seconds"]-first)
            self.fifo.append(f)
        return f

@contextlib.contextmanager
def live(geom,grid,tap=False,*,decoder=None):
    key=hashlib.sha256(grid).hexdigest()
    if geom.wire.epoch==99:
        from geometry_v11.quality.metric_wire import Source
        require(decoder is None,"do not bypass XYZ8 validation")
        rx=Source(geom.wire,grid,key,tap=tap)
    else:
        rx=mi.MetricInput(geom.wire,grid,key)
        if tap:rx.dec=Tap(geom.wire,grid,key)
    if decoder is not None:
        require(not tap and issubclass(decoder,mi.MetricDecoder),"expected diagnostic decoder")
        rx.dec=decoder(geom.wire,grid,key)
    stop=threading.Event()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):s.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        s.settimeout(.045)
        s.bind(("",SOURCE[1]))
        worker=threading.Thread(target=rx.run,args=(s,stop),daemon=True)
        worker.start()
        try:yield rx
        finally:
            stop.set()
            worker.join(3)
            require(not worker.is_alive(),"UDP reader still active")

def stats(x):
    if not x:return None
    a=np.asarray(x,dtype=np.float64)
    return {n:round(float(v),6) for n,v in zip(("min","p50","p95","max"),np.percentile(a,[0,50,95,100]))}

def rates(rows,duration):
    if len(rows)<2:return dict(wall_hz=len(rows)/duration)
    ids=[r["frame_id"] for r in rows]
    ticks=[r["certificate"]["tick"] for r in rows]
    gaps=[(b-a)&0xffffffff for a,b in zip(ids,ids[1:])]
    step=[(b-a)&0xffffffffffffffff for a,b in zip(ticks,ticks[1:])]
    span=sum(step)
    return dict(wall_hz=len(rows)/duration,delivered_hz=(len(rows)-1)*CLOCK/span if span else None,
                sensor_hz=sum(gaps)*CLOCK/span if span and max(gaps)<1<<31 else None,
                missing=sum(d-1 for d in gaps if 0<d<1<<31),reordered=sum(not 0<d<1<<31 for d in gaps),
                max_frame_gap=max(gaps),period_ms=stats([v*1000./CLOCK for v in step]),
                first=ids[0],last=ids[-1])
