"""Read local scalar witnesses, re-check joins and export only aggregate engineering metrics."""
from live_binding import RESULTS, get, require, sha, store, Path, re, stats, Counter
from bringup import check
from optical_gate import timing
import argparse,json

def folder(name,prefix):
    require(re.fullmatch(prefix+r"_\d{8}_\d{6}_\d{6}",name),"evidence folder")
    d=RESULTS/name
    require(d.resolve()==d,"redirected evidence")
    return d


def transport(name):
    d=folder(name,"optics")
    a,t,b=[get(d/(k+".json")) for k in ("summary","timing","numeric")]
    require(a["timing"]==sha(d/"timing.json") and t["evidence"]==sha(d/"numeric.json"),"evidence changed")
    binding=get(d/"start.json")["binding"]
    result=check(binding,b["rows"],b["samples"],b["serial"],a["uart_counters"],b["problem"],t)
    require(dict(result,timing=a["timing"])==a,"receipt comparison")
    r=a["rate"]
    src=a["sensor"]
    fields=("invalid_pct","trusted_pct","location_ms","alert_ms","commit_ms","skew_lines","support_rows","found")
    speed={k:r[k] for k in ("wall_hz","delivered_hz","sensor_hz","missing","reordered","max_frame_gap","period_ms") if k in r}
    summary=dict(hardware_matches=a["hardware_matches"],continuous=a["continuous"],
              elapsed_s=round(t["elapsed"],4),validated=t["validated"],checked=a["sampled"],matched=a["matched"],
              counts=a["udp"],c1=a["c1"],d1=a["d1"],uart=a["uart_counters"],timer=speed,
              metrics={k:src[k] for k in fields},issues=a["hardware_errors"],
              serial_crc_photometry=a["serial"]["confirmed"],a539=a.get("indications"),
              bilateral_samples_checked=640*480*2*t["validated"],grid_mismatch=t["counts"].get("row_fault",0),
              failed=bool(t["failure"]),source_sha256=sha(d/"summary.json"))
    return binding,summary


def route(binding):
    src=timing(binding["run"])
    report=get(src)
    require(binding["receipt"]==sha(src) and binding["bit"]==report["sha"] and
            report["profile"]==binding["calibration"] and report["pass_internal"],"route proof")
    sta=report["sta"]
    clock={}
    for k,c in sta["clocks"].items():
        a=c["checks"]
        require(len(a)==6 and all(v["violations"]==0 and v["slack"]>=0 for v in a.values()),"timing")
        clock[k]={label:x["slack"] for label,x in a.items()}
    require(len(clock)==5,"clock count")
    return dict(target="PG2L200H-6 FBB676",epoch=report["epoch"],seed=sta["seed"],resources=sta["resources"],
                internal_timing=sta["internal_pass"],gates=sta["gates"],slack_ns=clock,
                queue_dffs=report["queue"]["count"],io_constraints=sta["delays"],
                unknown_port_count=len(sta["unconstrained"]),external_timing=sta["external_pass"],
                source_sha256=sha(src))


def alignment(name,binding):
    from field_optics import aggregate
    d=folder(name,"alignment")
    result=get(d/"summary.json")
    require(result["results"]==sha(d/"results.json") and
            get(d/"source.json")["binding"]==binding,"wrong optical run")
    data=get(d/"results.json")
    actual=aggregate(data)
    require(actual==result["stats"],"feature statistics changed")
    return dict(frames=len(data),detector="SIFT mutual ratio + LK cycle",ground_truth=False,
                statistics=actual,source_sha256=sha(d/"summary.json"))


def corner(name,binding):
    require(re.fullmatch(r"grid_corners_\d{8}_\d{6}_\d{6}\.json",name),"corner receipt")
    path=RESULTS/name
    a=get(path)
    require(a["run"]==binding["run"] and a["grid"]==binding["grid"] and
            a["profile"]==binding["calibration"] and a["images_redetected"] is False,"corner proof")
    return dict(n=a["n"],train=a["train_count"],reserved=a["hold_count"],raw=a["raw_vertical_px"],
                cv=a["ideal"]["vertical_px"],raster=a["raster"]["vertical_px"],
                pixel_lattice_inverse_only=True,source_sha256=sha(path))


def make(args):
    binding,main=transport(args.experiments[0])
    evidence=[main]
    for other in args.experiments[1:]:
        k,r=transport(other)
        require(k==binding,"different firmware or JTAG session")
        evidence.append(r)
    require(any(v["hardware_matches"] for v in evidence),"no validated trial")
    return dict(routing=route(binding),trials=evidence,features=alignment(args.features,binding),
                tablet=corner(args.corners,binding),physical_size_accuracy_verified=False,
                hdmi_screen_observed=False,led_optically_observed=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--experiments",nargs="+",required=True)
    ap.add_argument("--features",required=True)
    ap.add_argument("--corners",required=True)
    ap.add_argument("--out",required=True)
    args=ap.parse_args()
    require(args.out.isalnum(),"local report ID")
    out=make(args)
    print(args.out,store(RESULTS/(args.out+".json"),out,True))
