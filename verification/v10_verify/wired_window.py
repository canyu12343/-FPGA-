"""Account for port traffic and validated OSC9 receipts on their common Windows QPC.

Counters are polled, not sampled on a datagram interrupt. Expose both
brackets and the extra time at the boundary. Never assert exact per-frame
absence or exact adapter attribution from a sampled delta.
"""
from station_meter import ROOT, BASE, read, report, digest, need, fingerprint, json, Path
from live_rate import audit
import re,sys
MASK=(1<<32)-1
KEYS=("rx","unicast","multicast","drop","bad","tx","tx_drop","tx_err")
def interval(a,b):
    dt=b["qpc"]-a["qpc"]
    need(dt>0,"QPC reversed")
    r={k:(b[k]-a[k])&MASK for k in KEYS}
    # One sample per ~250 ms. A 32-bit octet rollover is legal and
    # accumulated one step at a time. A reset is not a rollover.
    need(dt<10 and r["rx"]<=125000000*(dt+0.50) and
         all(r[k]<=1500000*(dt+0.5) for k in ("unicast","multicast","drop","bad")),"counter discontinuity")
    return r

def deltas(samples):
    need(len(samples)>=2,"no window")
    duration=samples[-1]["qpc"]-samples[0]["qpc"]
    r=dict.fromkeys(KEYS,0)
    longest=0.
    for a,b in zip(samples,samples[1:]):
        t=interval(a,b)
        longest=max(longest,b["qpc"]-a["qpc"])
        for k in KEYS:r[k]+=t[k]
    packets=r["unicast"]+r["multicast"]
    return dict(r,seconds=duration,max_poll_s=longest,
                observed_Mbps=r["rx"]*8/duration*1.e-6,received_per_s=packets/duration,
                received=packets,discard_fraction=r["drop"]/max(1,packets+r["drop"]))

def bracket(records,t0,t1):
    meta,*samples,tail=records
    need(tail.get("complete") and not meta["tx_enabled"] and tail["sent"]==0 and samples and
         all(not s["sent"] and not s["active"] and s["index"]==meta["port"] for s in samples),"not a passive capture")
    need(samples[0]["qpc"]<=t0<t1<=samples[-1]["qpc"] and
         all(a["qpc"]<b["qpc"] for a,b in zip(samples,samples[1:])),"incomplete port coverage")
    i=max(i for i,s in enumerate(samples) if s["qpc"]<=t0)
    j=next(j for j,s in enumerate(samples) if s["qpc"]>=t1)
    total=samples[i:j+1]
    middle=[s for s in total if t0<=s["qpc"]<=t1]
    need(all(s["oper"]==5 and s["speed"]==1000000000 and
             s["change"]==total[0]["change"] for s in total),"link interrupted")
    return dict(inside=deltas(middle),outside=deltas(total),
                before_s=t0-total[0]["qpc"],after_s=total[-1]["qpc"]-t1,
                wall_s=t1-t0,polls=len(total))

def evaluate(p,tag,name):
    need(p.parent==ROOT/"board_test_kit/results_v10" and p.name.startswith("wired_")
         and re.fullmatch(r"[a-z0-9_]{1,32}",tag),"bad output")
    rate=report(name)
    data=audit(name)
    sta=BASE/name
    f=p/("port_"+tag+".jsonl")
    begin=read(sta/"meter.json")["start"]
    end=read(sta/"summary.json")["end_perf_counter_s"]
    net=bracket([json.loads(s) for s in f.read_bytes().splitlines()],begin,end)
    amount=rate["spool"]["datagrams"]
    net.update(decoder_seen=amount,decoder_Mbps=amount*1440*8/(end-begin)*1.e-6,
               complete_content_Mbps=rate["frames"]*640*480*7*8/(end-begin)*1.e-6)
    result=dict(port=net,session=rate,decoder=data["decoder"],startup=data["startup"],
                data=data["data"],field_accuracy_verified=False,
                session_files=data["inputs"],submit_log=digest(sta/"submissions.jsonl"),
                timing=digest(sta/"meter.json"),card_trace=digest(f),
                counters_sampled=True,exact_packet_attribution=False,
                implementation=digest(Path(__file__)),source=fingerprint())
    extra=p/("status_"+tag)
    if extra.exists():
        s=read(extra/"summary.json")
        need(s["raw_sha256"]==digest(extra/"capture.bin") and not s["has_crc"] and
             not s["transport_verified"] and s["protocol"]=="OSC9_A539","unexpected telemetry")
        result.update(serial_diagnostic_only=s,serial_log=digest(extra/"summary.json"),serial_clock_matched=False)
    output=p/(name+"_wired.json")
    raw=json.dumps(result,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False).encode("utf8")
    if not output.exists():
        with output.open("xb") as stream:stream.write(raw)
    need(output.read_bytes()==raw,"different capture")
    print(name,rate)
    print(net,digest(output))

def test():
    def point(t):
        v=dict.fromkeys(KEYS,0)
        v.update(oper=5,speed=10**9,qpc=t,rx=(t*1024-1500)&MASK,drop=t,
                 unicast=2*t,change=1,index=16,active=False,sent=0)
        return v
    demo=[dict(port=16,tx_enabled=False),*[point(t) for t in range(6)],dict(complete=True,sent=0)]
    trial=bracket(demo,.1,4.9)
    need(trial["outside"]["rx"]==5120 and trial["inside"]["rx"]==3072 and trial["outside"]["drop"]==5,"counter wrap")
    for changes in (dict(rx=0),dict(speed=10**8),dict(sent=1),dict(oper=3),dict(qpc=1),dict(change=2)):
        copy=[dict(v) for v in demo]
        copy[4].update(changes)
        try:bracket(copy,.1,4.9)
        except ValueError:continue
        raise AssertionError(changes)
    print("PASS qpc, wrap, reset, speed, activity, carrier and sampling")
if __name__=="__main__":
    if sys.argv[1:]==["--test"]:test()
    else:evaluate(Path(sys.argv[1]).resolve(),*sys.argv[2:])

