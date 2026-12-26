"""Cross-check calibrated E92 through E99 UDP, C1 photometry, D1 topology. Only scalar receipts leave RAM."""
from live_binding import (decode, promote, live, RESULTS, require, store, stamp, sha, Path, stats, rates,
                          mg, mi, np, time, threading, Counter, json, CLOCK, reliable)
from region_live_v10 import port_check, Parser, read_uart, compare, serial, FIELDS
from geometry_v10.region_oracle import topology
from geometry_v11 import support_profile as exposure
import argparse,re,subprocess
from concurrent.futures import ThreadPoolExecutor
from collections import deque


def witness(geom,f):
    start=time.perf_counter()
    geom.identity(f)
    c=f["certificate"]
    q=f["disp_q"]
    conf=f["conf"]
    if geom.wire.epoch==99:
        from geometry_v11 import scene
        active,support=scene.foreground(q,conf)
        candidates,meta=scene.admitted(np.where(active,q,np.uint16(0)))
    else:
        candidates,meta,support=exposure.candidates(geom,q,conf)
    ref=topology(candidates)
    ref.update(meta)
    ref["support_rows"]=support
    pos=mg.proposal(candidates,geom.p)
    alert=mg.sectors(q,conf,geom.p)
    matches=all(c[k]==(pos[k] if pos else 0) for k in ("x0","y0","x1","y1","x_mm","y_mm","z_mm"))
    failures=[]
    if (not c["loc_ok"] or c["loc_error"] or c["found"]!=(pos is not None) or not matches):
        failures.append("FPGA_coordinates")
    if alert!=(c["global_alert"],c["sectors"]):failures.append("sector")
    if not 0<c["alert_ticks"]<=CLOCK//20:failures.append("alert_late")
    probe=dict(frame=f["frame_id"],fg=ref["fg"],loc_error=c["loc_error"])
    if geom.wire.epoch in (98,99):
        probe["axes"]=exposure.verify_support(q,conf)
    if geom.wire.epoch==99:
        from geometry_v11.quality.cloud_profile import validate
        import zlib
        n=validate(f["xyz8"],q,conf,geom.wire.constants)
        probe.update(points=n,point_crc=zlib.crc32(f["xyz8"]))
        if n!=f["xyz_count"] or probe["point_crc"]!=f["xyz_crc"]:failures.append("xyz8")
    for eye,k in (("left","l"),("right","r")):
        v=f["raw_"+eye][48:432,64:576]
        probe["mean_"+k]=int(v.sum())>>10
        probe["clip_"+k]=int(np.count_nonzero(v>=248))>>10
    if geom.wire.epoch in (93,94,95,96,97,98,99):
        from test_highlight import flags
        a,b=[f["raw_"+eye][48:432,64:576] for eye in ("left","right")]
        flat,local,dark=flags(a,b)
        old=max(int((v>=248).sum()) for v in (a,b))>=a.size//8 or max(a.mean(),b.mean())>=164.
        probe.update(flat=flat,mode94=local,dark=dark,bright=local if geom.wire.epoch in (94,95,96,97,98,99) else bool(old))
    click=geom.sample(f,320,240)
    if c["max_q"]:
        near=geom.sample(f,c["max_x"],c["max_y"])
        if "z_mm" not in near or abs(near["z_mm"]-geom.p["FB_MM_Q4"]/c["max_q"])>.01:
            failures.append("nearest_depth")
    return dict(pair=f["frame_id"],tick=c["tick"],crc32=f["crc32"],probe=probe,ref=ref,
                proposal=pos,center=click,alert=alert,errors=failures,ms=1000*(time.perf_counter()-start))


def check(binding,rows,samples,packets,counters,errors,timing):
    issues=Counter(errors)
    by_pair={}
    for tag in ("commit","regions"):
        block=[v for v in packets if v["kind"]==tag]
        by_pair[tag]={v["pair"]:v for v in block}
        if len(block)!=len(by_pair[tag]) or serial.gaps(block).get("reset_or_reorder"):
            issues[tag+"_order"]+=1
    optical=compare([s["probe"] for s in samples],packets,counters)
    if not optical["confirmed"]:issues["C1_photometry"]+=1
    by_id={r["frame_id"]:r for r in rows}
    if len(by_id)!=len(rows) or len(set(x["pair"] for x in samples))!=len(samples):issues["duplicate"]+=1
    matched=0
    for v in samples:
        i=v["pair"]
        issues.update(v["errors"])
        r=by_id.get(i)
        if r is None or (v["tick"],v["crc32"])!=(r["certificate"]["tick"],r["crc32"]):
            issues["identity"]+=1
            continue
        c,d=by_pair["commit"].get(i),by_pair["regions"].get(i)
        if not c or not d:
            issues["missing_uart"]+=1
            continue
        if not d["ok"] or d["epoch"]!=binding["epoch"] or c["loc_errors"]:
            issues["UART_fault"]+=1
            continue
        probe=v["probe"]
        if binding["epoch"] in (94,95,96,97,98,99) or "bright" in probe:
            if (bool(c["decision"]&32),bool(c["decision"]&16))!=(probe["bright"],probe["dark"]):
                issues["illumination"]+=1
                continue
        bad=[n for n in FIELDS if v["ref"][n]!=d[n]]
        if bad:issues.update(bad)
        elif not v["errors"]:matched+=1
    if timing["failure"]:issues["stream"]+=1
    if len(rows)!=timing["validated"]:issues["validation_count"]+=1
    if timing["validated"]<120 or len(samples)<120:issues["short"]+=1
    if len(samples)!=len(rows):issues["unchecked"]+=abs(len(rows)-len(samples))
    certs=[v["certificate"] for v in rows]
    telemetry={k:stats([c[k] for c in certs]) for k in
               ("skew_lines","line_l","dt_cyc","location_ms","commit_ms","alert_ms")}
    telemetry.update(invalid_pct=stats([c["invalid"]/3072 for c in certs]),
                     trusted_pct=stats([100-c["excluded"]/3072 for c in certs]),
                     support_rows=stats([v["ref"]["support_rows"] for v in samples]),
                     found=sum(c["found"] for c in certs),severity=dict(Counter(str(c["global_alert"]) for c in certs)),
                     mean_l=stats([v["probe"]["mean_l"]/192 for v in samples]),
                     mean_r=stats([v["probe"]["mean_r"]/192 for v in samples]),
                     center_Z_mm=stats([v["center"]["z_mm"] for v in samples if "z_mm" in v["center"]]),
                     probe_ms=stats([v["ms"] for v in samples]))
    if binding["epoch"]==99:
        pts=[v["probe"]["points"] for v in samples]
        telemetry.update(xyz_slots=12792,xyz_points=stats(pts),xyz_checked=len(pts)*12792)
        if not pts or max(pts)==0:issues["no_cloud"]+=1
    if binding["epoch"] in (98,99):
        telemetry["axes_pct"]=stats([v["probe"]["axes"]/3072 for v in samples])
    if samples and "bright" in samples[0]["probe"]:
        telemetry.update(bright_frames=sum(int(v["probe"]["bright"]) for v in samples),
                         saturated_patches=sum(int(v["probe"]["flat"]) for v in samples),
                         would_reduce_e94=sum(int(v["probe"]["mode94"]) for v in samples))
    legacy=[p for p in packets if p["kind"]=="status"]
    # A5 39 has no CRC. Report the indications, never use them as an optical proof.
    lamps=dict(Counter(x["lamps"] for x in legacy))
    pins={k:sum(bool(p[k]) for p in legacy) for k in
          ("pipeline","preview","link_gate","hdmi_init","hdmi_error","init_errors")}
    status=dict(n=len(legacy),crc_protected=False,lamps=lamps,high=pins)
    if legacy:
        status.update(lost_delta=(legacy[-1]["lost32"]-legacy[0]["lost32"])&0xffffffff,
                      stale_delta=(legacy[-1]["stale16"]-legacy[0]["stale16"])&0xffff)
    quality=rates(rows,timing["elapsed"])
    if binding.get("run","").startswith(("swift_","guard42_","osr1_","osr2_")):
        from geometry_v11.studio.cadence import line_ok, interval
        if not certs or not all(line_ok(c) for c in certs):
            issues["swift_line_period"]+=1
        for a,b in zip(rows,rows[1:]):
            gap=(b["frame_id"]-a["frame_id"])&0xffffffff
            dt=(b["certificate"]["tick"]-a["certificate"]["tick"])&0xffffffffffffffff
            if not interval(dt,gap,42):
                issues["swift_frame_period"]+=1
        if not 41.8 <= (quality.get("sensor_hz") or 0.) <= 42.25:
            issues["swift_sensor_rate"]+=1
        telemetry.update(line_r=stats([c["line_r"] for c in certs]),capture_class=42)
    fatal=("crc","row_fault","phase","point_count","nearest","ccl_status","timestamp",
           "inconsistent","conflict","ccl_range","time_order","illegal_code","metadata",
           "cloud_mismatch","cloud_conflict")
    for key in fatal:
        if timing["counts"].get(key):issues[key]+=timing["counts"][key]
    return dict(binding=binding,hardware_matches=not issues,hardware_errors=dict(issues),
                matched=matched,sampled=len(samples),validated=timing["validated"],
                udp=timing["counts"],rate=quality,sensor=telemetry,serial=optical,
                indications=status,c1=len(by_pair["commit"]),d1=len(by_pair["regions"]),uart_counters=dict(counters),
                continuous=bool(rows and quality.get("missing")==0 and quality.get("reordered")==0 and
                         not timing["spool"]["recoveries"] and quality["period_ms"]["max"]<50),
                accuracy_verified=False)


def diagnostic_port(name):
    require(re.fullmatch(r"COM[1-9]\d{0,2}",name),"invalid COM name")
    if name=="COM9":return port_check()
    script=r"""$a=@(Get-CimInstance Win32_SerialPort -Filter "DeviceID='__PORT__'" |
      Where-Object {$_.PNPDeviceID -match '^USB\\VID_10C4&PID_EA60\\'})
    if($a.Count -ne 1){exit 1}""".replace("__PORT__",name)
    r=subprocess.run(["pwsh.exe","-NoProfile","-NonInteractive","-Command",script],
               capture_output=True,timeout=45,creationflags=0x08000000)
    require(not r.returncode,"missing designated PG200 USB UART")


class OrderedAudit:
    """Verify complete frames concurrently. Never skip an audit to meet the deadline."""
    def __init__(self,pool,geom,records,limit):
        self.pool=pool
        self.geom=geom
        self.records=records
        self.pending=deque()
        self.limit=limit
        self.high=0

    def add(self,frame):
        if len(self.pending)>=self.limit:self.take()
        self.pending.append(self.pool.submit(witness,self.geom,frame))
        self.high=max(len(self.pending),self.high)
        while self.pending and self.pending[0].done():self.take()

    def take(self):
        self.records.append(self.pending.popleft().result())

    def finish(self):
        while self.pending:self.take()


def run(wired,seconds,activate=False,uart_name="COM9"):
    require(8<=seconds<=300,"8..300 seconds")
    binding,geom,grid=decode(wired)
    diagnostic_port(uart_name)
    d=RESULTS/("optics_"+stamp())
    require(d.resolve()==d,"session path")
    d.mkdir()
    print(d.name,flush=True)
    driver=mi.version()
    if geom.wire.epoch==99:
        from geometry_v11.quality.metric_wire import version
        driver.update(xyz=version())
    store(d/"start.json",dict(binding=binding,driver=driver,entry=sha(Path(__file__)),seconds=seconds))
    uart_stop,ready=threading.Event(),threading.Event()
    packets,problem,rows,samples=[],[],[],[]
    parser=Parser()
    uart=threading.Thread(target=read_uart,args=(uart_name,uart_stop,ready,packets,parser,problem),daemon=True)
    failure=""
    uart.start()
    try:
        require(ready.wait(5) and not problem,"no diagnostic receiver")
        begin=time.perf_counter()
        lanes=3 if geom.wire.epoch in (98,99) else 1
        with ThreadPoolExecutor(max_workers=lanes,thread_name_prefix="wire_check") as pool:
            audit=OrderedAudit(pool,geom,samples,2*lanes)
            with live(geom,grid,tap=True) as rx:
                while time.perf_counter()-begin<seconds and not rx.closed:
                    rows.extend(rx.drain()[0])
                    if not rx.dec.fifo:time.sleep(.001)
                    elif lanes==1:samples.append(witness(geom,rx.dec.fifo.popleft()))
                    else:audit.add(rx.dec.fifo.popleft())
            elapsed=time.perf_counter()-begin
            rows.extend(rx.drain()[0])
            while rx.dec.fifo:
                if lanes==1:samples.append(witness(geom,rx.dec.fifo.popleft()))
                else:audit.add(rx.dec.fifo.popleft())
            audit.finish()
            failure=rx.failure
    finally:
        uart_stop.wait(.23)
        uart_stop.set()
        uart.join(3)
        if uart.is_alive():problem.append("UART_timeout")
    evidence=store(d/"numeric.json",dict(rows=rows,samples=samples,serial=packets,problem=problem))
    timing=dict(elapsed=elapsed,counts=dict(rx.dec.counts),validated=rx.dec.validated,peak=rx.high_water,
                max_delay=rx.max_delay,spool=rx.details(),failure=failure,evidence=evidence,
                audit_workers=lanes,audit_pending_peak=audit.high)
    store(d/"timing.json",timing)
    out=check(binding,rows,samples,packets,parser.counters,problem,timing)
    out["timing"]=sha(d/"timing.json")
    store(d/"summary.json",out)
    print("VALID",out["validated"],"MATCH",out["matched"],"errors",out["hardware_errors"],
          "stream",failure,out["udp"],"rate",out["rate"],flush=True)
    print("SENSOR",out["sensor"],flush=True)
    print("STATUS (no CRC)",out["indications"],flush=True)
    if activate:promote(wired,d)
    return out

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("wired")
    parser.add_argument("--seconds",type=int,default=24)
    parser.add_argument("--activate",action="store_true")
    parser.add_argument("--uart",default="COM9")
    args=parser.parse_args()
    result=run(args.wired,args.seconds,args.activate,args.uart)
    raise SystemExit(0 if result["hardware_matches"] else 1)
