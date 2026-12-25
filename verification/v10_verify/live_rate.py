"""Independent chronology and dropout accounting for genuine OSC9 sessions.

Do not infer lossless throughput from a short good section. Always report the
session's original strict gate, along with the sealed full-session counters.
"""
from pathlib import Path
import hashlib,re,sys,json,math,statistics
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_audit_v9 import verify
from contest_record_v9 import BASE

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def need(ok,label):
    if not ok:raise ValueError(label)
def read(p):return json.loads(p.read_bytes())
def time_stats(values):
    return dict(min=min(values),p50=statistics.median(values),
                p95=sorted(values)[math.ceil(.95*len(values))-1],max=max(values))
def burst(r):
    clock=0
    skipped=boundary=0
    streak=peak=1
    gaps=[]
    for a,b in zip(r,r[1:]):
        n=(b['frame_id']-a['frame_id'])&0xffffffff
        dt=(b['certificate']['tick']-a['certificate']['tick'])&0xffffffffffffffff
        need(0<n<2**31 and 0<dt<2**63,"reset or nonmonotonic clock: inspect session")
        delta=b["seconds"]-a["seconds"]
        need(0<delta,"host time")
        gaps.append(1e3*delta)
        clock+=dt
        skipped+=n-1
        bad=(n!=1 or a['generation']!=b['generation'])
        boundary+=int(bad)
        streak=1 if bad else streak+1
        peak=max(streak,peak)
    span=r[-1]["seconds"]-r[0]["seconds"]
    declared=len(r)+skipped
    certificates=[f['certificate'] for f in r]
    unique=len({f['crc32'] for f in r})
    dt=clock/27000000.
    return dict(span_s=span,board_time_s=dt,ids_in_span=declared,absent_ids=skipped,
                good_id_fraction=len(r)/declared,observed_id_rate=(declared-1)/dt,
                receive_fps=(len(r)-1)/span,accepted_per_board_second=(len(r)-1)/dt,
                cadence_ms=time_stats(gaps),generation_or_id_gaps=boundary,longest_contiguous_frames=peak,
                distinct_payload_crc=unique,
                usable_pixel_pct=time_stats([100*(1-s["excluded"]/307200.) for s in certificates]),
                fastest_alert_ms=min(s["alert_ms"] for s in certificates),
                slowest_alert_ms=max(s["alert_ms"] for s in certificates),
                vertical_sync_lines=time_stats([abs(s["dt_cyc"])/min(s["line_l"],s["line_r"]) for s in certificates]))

def audit(name):
    need(re.fullmatch(r"OSC9_\d{8}_\d{6}_\d{3,6}",name),"invalid identifier")
    d=BASE/name
    need(d.resolve()==d,"linked session")
    original=verify(d)
    h=read(d/"profile.json")
    summary=read(d/"summary.json")
    need(h["mode"]=="identity" and h["source"] in ("udp_headless","udp_gui","udp_live") and
         h["peer"]==["192.168.77.2",52010] and not h["camera"],"diagnostic only")
    inputs={f:digest(d/f) for f in ("profile.json","frames.jsonl","actions.jsonl","summary.json")}
    r=[json.loads(x) for x in (d/"frames.jsonl").read_bytes().splitlines()]
    need(len(r)==summary['frames'] and summary['passed_transport']==original["transport"],"wrong accounting")
    details={}
    if len(r)>1:
        details=burst(r)
        need(abs(details["receive_fps"]-summary['receipt_fps'])<1.e-8 and
             abs(details["accepted_per_board_second"]-summary["capture_fps"])<1.e-8 and
             details["generation_or_id_gaps"]==summary["gap_count"],"different clocks")
    shown=summary["unique_display_submissions"]
    return dict(session=name,profile=h["mode"],source=h["source"],clock_hz=h["fps_clock_hz"],
                complete=len(r),transport=summary["passed_transport"],issues=summary["issues"],
                decoder=summary["decoder"],startup=summary["startup"],spool=summary.get("spool"),
                error=summary.get("receiver_error"),shown=shown,field_accuracy_verified=False,
                data=details,inputs=inputs,implementation=digest(Path(__file__)))

if __name__=="__main__":
    data=audit(sys.argv[1])
    if len(sys.argv)==3:
        folder=Path(sys.argv[2]).resolve()
        need(folder.parent==ROOT/'board_test_kit/results_v10' and folder.name.startswith("wired_"),"wrong output path")
        file=folder/(sys.argv[1]+"_rate.json")
        raw=json.dumps(data,sort_keys=True,indent=2,allow_nan=False).encode()
        if not file.exists():
            with file.open("xb") as f:f.write(raw)
        need(file.read_bytes()==raw,"result changed")
    print({k:v for k,v in data.items() if k not in ("inputs","implementation")},flush=True)
