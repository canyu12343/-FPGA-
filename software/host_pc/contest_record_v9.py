"""OSC9 frame receipts. The display, solver and USB clock never determine acquisition FPS."""
from workstation_depth_v9 import Rx,STALE,np
from udp_contest_v9 import Profile,Decoder,CLOCK,CERT,KEYS,DTYPE,certificate,SOURCE
from dataclasses import asdict
from pathlib import Path
from collections import deque
from datetime import datetime,timezone
import hashlib,json,math,time,zlib

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/"verification/board_test_kit/results_v9/station"
MASK64=(1<<64)-1
NO_RESULT="no_complete_frame"


def new_run(folder=None):
    name=datetime.now().strftime("OSC9_%Y%m%d_%H%M%S_%f")
    target=(Path(folder) if folder else BASE/name).resolve()
    if BASE.resolve()!=BASE or BASE not in target.parents:
        raise ValueError("select a new output below "+str(BASE))
    target.mkdir(parents=True,exist_ok=False)
    return target


def dump(data):
    return json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":"),
                      default=lambda x:x.item() if isinstance(x,np.generic) else x.tolist())


def receipt(f):
    return {k:f[k] for k in ("frame_id","generation","seconds","width","height","calib_id","cfg_epoch",
                              "flags","frac","dline","crc32","certificate")}


def sample_id(f):
    return (f["generation"],f["calib_id"],f["cfg_epoch"],f["frame_id"],f["certificate"]["tick"],f["crc32"])


def save_sample(folder,f):
    # No lossy coding and no guessed depth at invalid pixels.
    name=f"pair_{f['frame_id']:08x}_{f['certificate']['tick']:016x}"
    raw=f["raw"]
    if len(raw)!=7*f["width"]*f["height"] or zlib.crc32(raw)!=f["crc32"]:raise ValueError("sample_payload")
    with (folder/(name+".osc9")).open("xb") as stream:stream.write(raw)
    row=dict(receipt(f),sha256=hashlib.sha256(raw).hexdigest(),peer=SOURCE)
    with (folder/(name+".json")).open("x",encoding="utf-8") as stream:stream.write(dump(row)+"\n")
    return name


def verify_sample(path):
    """Check saved evidence offline. This function is not a live receiver."""
    data=json.loads(path.read_bytes())
    raw=path.with_suffix(".osc9").read_bytes()
    if (data["peer"]!=list(SOURCE) or data["width"]!=640 or data["height"]!=480 or data["frac"]!=6 or
            data["flags"]!=Profile(640,480,data["calib_id"],data["cfg_epoch"],bool(data["flags"]&16)).flags|1 or
            len(raw)!=640*480*7 or hashlib.sha256(raw).hexdigest()!=data["sha256"] or zlib.crc32(raw)!=data["crc32"]):
        raise ValueError("sample_content")
    pixels=np.frombuffer(raw,dtype=DTYPE).reshape(480,640)
    stats=data["certificate"]
    checked=certificate(CERT.pack(*(stats[k] for k in KEYS)),pixels,data["calib_id"],data["dline"])
    if checked!=stats:raise ValueError("sample_certificate")
    return data


class Receiver(Rx):
    def __init__(self,profile):
        super().__init__(profile)
        self.dec=Decoder(profile)
        self.receipts=deque()
        self.baseline=None
        self.hw=deque(maxlen=60)

    def ingest(self,data,peer,now):
        dec=self.dec
        old=dec.generation
        if data is None:
            dec.expire(now)
            f=None
        else:f=dec.push(data,peer,now)
        if f is None and old==dec.generation:return
        with self.lock:
            if self.closed:return
            if old!=dec.generation or (f and self.ring and not 0<now-self.ring[-1]["seconds"]<STALE):
                self.gen+=1
                self.ring.clear()
                self.times.clear()
            if not self.ring:self.hw.clear()
            if f:
                self.ring.append(f)
                self.times.append(now)
                self.hw.append(f["certificate"]["tick"])
                if self.baseline is None:self.baseline=dict(self.dec.counts)
                self.receipts.append(receipt(f))

    def drain(self):
        with self.lock:
            data=self.receipts
            self.receipts=deque()
            delta=(self.hw[-1]-self.hw[0])&MASK64 if len(self.hw)>1 else 0
            hz=(len(self.hw)-1)*CLOCK/delta if delta and self.ring else 0.
        return data,hz


def stat(values):
    a=np.asarray(values,dtype="d")
    return dict(min=float(a.min()),median=float(np.median(a)),p95=float(np.quantile(a,.95)),max=float(a.max()))


def qualify(rows,counts,initial,end):
    """Evaluate the entire connected run starting at the first complete frame.
    Before that frame the socket can open midway through a previous frame.
    Counts from that startup prefix remain visible. Never select a best window.
    """
    out=dict(frames=len(rows),decoder=counts,startup=initial or {},issues=[],passed_transport=False,
             calibrated=False,field_accuracy_verified=False)
    issues=out["issues"]
    if not rows:
        issues.append(NO_RESULT)
        return out
    f0,f1=rows[0],rows[-1]
    out["calibrated"]=bool(f0["calib_id"])
    stamps=[r["certificate"] for r in rows]
    ticks=[(b["tick"]-a["tick"])&MASK64 for a,b in zip(stamps,stamps[1:])]
    wrong=sum(((b["frame_id"]-a["frame_id"])&0xffffffff)!=1 or a["generation"]!=b["generation"]
              for a,b in zip(rows,rows[1:]))
    bad_clock=sum(not 0<t<=CLOCK*.090 for t in ticks)
    bad_meta=sum((r["calib_id"],r["cfg_epoch"],r["flags"],r["frac"],r["width"],r["height"])
                 !=(f0["calib_id"],f0["cfg_epoch"],f0["flags"],6,640,480) for r in rows)
    order=sum(b["seconds"]<=a["seconds"] for a,b in zip(rows,rows[1:]))
    skew=[abs(c["dt_cyc"])/min(c["line_l"],c["line_r"]) for c in stamps]
    host_s=f1["seconds"]-f0["seconds"]
    active_s=sum(ticks)/CLOCK
    capture=len(ticks)/active_s if active_s>0 else 0.
    rx=len(ticks)/host_s if host_s>0 else 0.
    if len(rows)<301 or active_s<10.:issues.append("under_10s_or_301_frames")
    if bad_meta:issues.append("metadata")
    if wrong or bad_clock or order:issues.append("continuity")
    if capture<30:issues.append("capture_under_30")
    if rx<29.5:issues.append("receive_under_29_5")
    if max(skew)>1.:issues.append("over_one_line")
    if not 0<=end-f1["seconds"]<STALE:issues.append("stale")
    faults={k:v-(initial or {}).get(k,0) for k,v in counts.items() if k not in ("complete","foreign")
            and v>(initial or {}).get(k,0)}
    if faults or counts.get("complete",0)!=len(rows):issues.append("wire")
    if any(c["alert_ticks"]>CLOCK//20 for c in stamps):issues.append("alert_over_50ms")
    if any(c["loc_error"] or not c["loc_ok"] for c in stamps):issues.append("ccl_failure")
    if any(c["excluded"]>=640*480 for c in stamps):issues.append("no_reliable_pixels")
    out.update(first=f0["frame_id"],last=f1["frame_id"],capture_s=active_s,receipt_s=host_s,
               capture_fps=capture,receipt_fps=rx,wire_faults=faults,gap_count=wrong,bad_clock=bad_clock,
               skew_abs_lines=stat(skew),invalid_pct=stat([100*c["invalid"]/(640*480) for c in stamps]),
               excluded_pct=stat([100*c["excluded"]/(640*480) for c in stamps]),
               alert_ms=stat([c["alert_ms"] for c in stamps]),loc_ms=stat([c["location_ms"] for c in stamps]),
               candidates=sum(c["found"] for c in stamps),commit_ms=stat([c["commit_ms"] for c in stamps]),
               passed_transport=not issues)
    return out


class Session:
    def __init__(self,folder,profile,lock,source="offline_test"):
        if source not in ("offline_test","udp_headless","udp_gui"):raise ValueError("session_source")
        self.source=source
        self.folder=folder
        cfg=dict(start=datetime.now(timezone.utc).isoformat(),peer=SOURCE,profile=asdict(profile),source=source,
                 format="OSC9-2",mode="calibrated" if lock else "identity",fps_clock_hz=CLOCK,
                 input_hashes=list(lock.signature) if lock else [],camera=lock.cam if lock else None,
                 field_accuracy_verified=False)
        if source!="offline_test":
            from contest_decision_v9 import POLICY
            cfg.update(format="OSC9-3",measurement_policy=POLICY)
        (folder/"profile.json").write_text(dump(cfg)+"\n",encoding="utf-8")
        self.log=(folder/"frames.jsonl").open("x",encoding="utf-8")
        self.events=(folder/"actions.jsonl").open("x",encoding="utf-8")
        self.rows=[]
        self.checkers=[]
        self.surfaces=[]
        self.witness=None
        self.rendered=0
        self.last=None

    def collect(self,receiver):
        new,hz=receiver.drain()
        for r in new:
            self.log.write(dump(r)+"\n")
            self.rows.append(r)
        if new:self.log.flush()
        return hz

    def action(self,r):
        self.events.write(dump(r)+"\n")
        self.events.flush()
        if r.get("kind")=="epipolar":self.checkers.append(r)
        if r.get("kind")=="visible_surface":self.surfaces.append(r)

    def shown(self,f):
        if f is not None:
            key=(f["generation"],f["frame_id"],f["certificate"]["tick"])
            if self.last!=key:
                self.rendered+=1
                self.last=key

    def finish(self,receiver,end,failure):
        from contest_epipolar_v9 import ensemble
        self.collect(receiver)
        self.log.close()
        self.events.close()
        result=qualify(self.rows,dict(receiver.dec.counts),receiver.baseline,end)
        result.update(source=self.source,end_perf_counter_s=end,receiver_error=failure or "")
        result["unique_display_submissions"]=self.rendered
        result["location_timing"]=self.witness
        tagged=self.surfaces
        result["surface"]=dict(attempts=len(tagged),found=sum(bool(a["found"]) for a in tagged),
                               two_eye_checks=sum(a.get("evidence")=="two_eyes_q6_ring" for a in tagged),
                               rejected=sum(not a["found"] for a in tagged),
                               algorithm_ms=stat([r["ms"] for r in tagged]) if tagged else None,
                               last_packet_to_result_ms=stat([r["last_packet_to_result_ms"] for r in tagged]) if tagged else None,
                               end_to_end_ms=None)
        if hasattr(receiver,"high_water"):
            result["spool"]=dict(datagrams=receiver.seen,peak=receiver.high_water,capacity=8192,
                                  max_read_lag_ms=receiver.max_delay*1000)
        try:result["checker"]=ensemble(self.checkers)
        except ValueError as e:result["checker"]=dict(reason=str(e))
        if failure:
            result["issues"].append(failure)
            result["passed_transport"]=False
        result["sha256"]={k:hashlib.sha256((self.folder/k).read_bytes()).hexdigest()
                          for k in ("frames.jsonl","actions.jsonl","profile.json")}
        with (self.folder/"summary.json").open("x",encoding="utf-8") as file:
            file.write(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
        return result


def export_cloud(folder,name,f,cam):
    """One vertex per trusted point inside the declared viewing range. No triangles or interpolation."""
    from contest_geometry_v9 import measured_points
    xyz,y,q=measured_points(f,cam,1)
    if not len(q):raise ValueError("no_trusted_points")
    out=np.empty(len(q),dtype=[("xyz","<f4",(3,)),("gray","u1"),("q","<u2")])
    out["xyz"],out["gray"],out["q"]=xyz,y,q
    header=("ply\nformat binary_little_endian 1.0\ncomment PG200 OSC9 left camera mm, Y down, 120 to 4500 mm\n"
            f"comment frame {f['frame_id']} calibration {f['calib_id']:08x} CRC32 {f['crc32']:08x}\n"
            f"element vertex {len(q)}\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar intensity\nproperty ushort disparity_q6\nend_header\n")
    path=folder/(name+".ply")
    with path.open("xb") as file:
        file.write(header.encode("ascii"))
        file.write(out.tobytes())
    return dict(ply=path.name,points=len(q),ply_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
