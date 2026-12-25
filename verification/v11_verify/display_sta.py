"""Physical validation for the DDR display bus and 56/78.4 MHz DVP variants.

The former station required rise/rise on SDR video data. Both extrema of
a real ODDR are relevant. Inspect the actual mapped data and control ports,
then retain their unmodified launch edges in the pin report. This module
does not modify the historical STA readers or their stored measurements.
"""
from optical_gate import Path,need,read,sha,re
from board_report import CLOCKS,worst,REF,RATE
from check_pin_times import CORNERS,DVP,RGB,RGMII,rows,camera,ps


def registered_bus(net):
    cells={}
    ports=["vs_out","hs_out","de_out"]+[f"{k}_out[{i}]" for k in "bgr" for i in range(8)]
    for row in re.findall(r"^\s*GTP_ODDR_E1\s+[^;]+;",net,re.M):
        if not ("clock_pin" in row or ".video_pin" in row):
            continue
        m=re.search(r"each_pin\[(\d+)\]\.video_pin",row)
        name=ports[int(m[1])] if m else "pix_clk"
        need(name not in cells and '.ODDR_MODE("SAME_EDGE")' in row,"output register mode")
        wires=re.findall(r"\.(Q|D0|D1|CE|RS|CLK)\s*\(([^)]+)\)",row)
        d0=f"pixels[{m[1]}]" if m else "1'b0"
        d1=d0 if m else "1'b1"
        expected=dict(Q="nt_"+name,CE="1'b1",RS="1'b0",CLK="pix",D0=d0,D1=d1)
        need(len(wires)==6 and dict(wires)==expected,"unexpected DDR source "+name)
        cells[name]=expected
    need(set(cells)==set(ports+["pix_clk"]),"incomplete DDR video pad set")
    return cells


# Package envelope from v9 check_pin_times, including DDR video extrema.
def output(tab,clk,c,period):
    video=clk=="pix74"
    forwarded="pix_clk" if video else "txc"
    pads=RGB if video else RGMII
    data={p:tab[(clk,p,c)] for p in [*pads,forwarded]}
    for name,(a,b,edges,ref) in data.items():
        need(a>=b and ref=="clk_27m","C2O reference "+name)
        if video:need(edges in ("rf","fr","ff","rr"),"video output edge "+name)
    # Bound all pins including control; bus skew in the summary covers only each named vector.
    early=min(pads,key=lambda p:data[p][1])
    late=max(pads,key=lambda p:data[p][0])
    dl,dh=data[early][1],data[late][0]
    ch,cl=data[forwarded][:2]
    # A sample inside an eye requires delay > dh-cl and < UI + dl-ch,
    # before receiver setup/hold and board skew. With inverted pix_clk, the
    # nominal sampling offset is half a cycle IF the receiver samples rising.
    # With unshifted TXC, delay must come from outside the transmitting FPGA.
    ui=period if video else period/2
    low=dh-cl
    high=ui+dl-ch
    d=dict(period_ps=period,ui_ps=ui,earliest_pin=early,latest_pin=late,min_data_ps=dl,max_data_ps=dh,
           min_clock_ps=cl,max_clock_ps=ch,offset_min_exclusive_ps=low,offset_max_exclusive_ps=high,
           per_port={p:dict(max_ps=v[0],min_ps=v[1],extrema_edges=v[2]) for p,v in data.items()})
    if video:d.update(if_rising_before_ps=period/2-low,if_rising_after_ps=high-period/2)
    return d


def extract(rtr,route):
    inp=rows(rtr,"Input Ports Setup/Hold")
    out=rows(rtr,"Output Ports Clock-to-out")
    cameras={k:{c:camera(inp,k,c) for c in CORNERS} for k in DVP}
    buses={k:{c:output(out,k,c,ps(route["clocks"][k]["period"])) for c in CORNERS} for k in ("pix74","mac125")}
    def worst(field):
        return max(x["all_10"][field] for cam in cameras.values() for x in cam.values())
    video=buses["pix74"].values()
    net=buses["mac125"].values()
    summary=dict(dvp_all_setup_ps=worst("setup_ps"),dvp_all_hold_ps=worst("hold_ps"),
                 video_if_rising_before_ps=min(x["if_rising_before_ps"] for x in video),
                 video_if_rising_after_ps=min(x["if_rising_after_ps"] for x in video),
                 rgmii_required_delay_above_ps=max(x["offset_min_exclusive_ps"] for x in net),
                 rgmii_required_delay_below_ps=min(x["offset_max_exclusive_ps"] for x in net))
    return dict(clocks=buses,dvp=cameras,summary=summary)


# Keep the legacy parser's corner, count and sign checks for both DVP periods.
def sta(rtr,ror,clocks,rates):
    out={}
    for name in clocks:
        matches=re.findall(r"^ *"+re.escape(name)+r"\s+([\d.]+) MHz\s+([\d.]+) MHz\s+([\d.]+)\s+([\d.]+)\s+([-\d.]+)\s*$",rtr,re.M)
        need(len(matches)==1,"missing fmax "+name)
        target,fmax,period,minimum,slack=map(float,matches[0])
        need(abs(target-rates[name])<.002 and abs(1000/period-target)<.002,"clock frequency "+name)
        out[name]=dict(target=target,fmax=fmax,period=period,minimum=minimum,wns=slack,checks={})
    for corner in ("Slow","Fast"):
        for kind in ("Setup","Hold","Minimum Pulse Width"):
            key=f"{kind} Summary({corner} Corner):"
            block=rtr.split(key,1)[1].split("====",1)[0]
            for name in clocks:
                m=re.search(r"^ *"+re.escape(name)+rf"\s+(?:{name}\s+)?([+\d.-]+)\s+([+\d.-]+)\s+(\d+)\s+(\d+)\s*$",block,re.M)
                need(m,key+name)
                w,t,v,e=m.groups()
                out[name]["checks"][corner+" "+kind]=dict(slack=float(w),total_slack=float(t),violations=int(v),endpoints=int(e))
    passed="All Constraints Met" in rtr
    for n,d in out.items():
        need(abs(d["wns"]-d["checks"]["Slow Setup"]["slack"])<.0011,"WNS mismatch "+n)
        passed &= d["fmax"]>=d["target"] and all(x["violations"]==0 and x["endpoints"]>0 and
            x["slack"]>=0 and x["total_slack"]==0 for x in d["checks"].values())
    def count(k,n):
        v=re.findall(r"^\|\s*\+?\s*"+re.escape(k)+r"\s*\|\s*(\d+)\s*\|",ror,re.M)
        need(len(v)==n,"resource count "+k)
        return sum(map(int,v))
    res=dict(lut=count("LUT",2),logic=count("LUT as Logic",2),lutm=count("LUT as Memory",1),ff=count("FF",2),
             grid=count("DRM(grid)",1),apm=count("APM",1))
    return out,res,passed


def validate(d):
    base="contest_board_v9"
    p=d/"prj_tasks/pnr_1"
    syn=d/"prj_tasks/syn_1/synthesize"
    report=p/"report_timing"/(base+".rtr")
    route=p/"place_route"/(base+".ror")
    actual=route.parent/(base+"_prr_route_optimize.prt")
    summary=syn/(base+".snr")
    netlist=syn/(base+"_syn.vm")
    sources=[report,route,actual,summary,netlist,d/"build.log",d/"status.log",d/"src/io_v8.fdc"]
    need(re.fullmatch(r"(?:swift|screen)_\d{8}_\d{6}_\d{6}_s[123]",d.name),"display run")
    need(all(p.resolve()==p for p in sources),"linked evidence")
    speedy=d.name.startswith("swift_")
    log=read(d/"build.log")
    status=read(d/"status.log")
    seeds=re.findall(r"^GBE_V9_PLACE_SEED (\d+)\s*$",log,re.M)
    need(len(seeds)==1,"placement seed")
    seed=int(seeds[0])
    need(seed==int(d.name[-1]) and "GBE_V9_COMPLETE" in log and "DONE "+d.name in status,
         "unfinished or wrong seed")
    timing,util,synthesis=map(read,(report,route,summary))
    fdc=read(d/"src/io_v8.fdc")
    io=re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",fdc)
    need(len(io)==len(dict(io))==len(set(v for k,v in io))==80,"duplicate pins")
    lines=[r.split("|") for r in read(actual).splitlines()]
    real=[(r[4],r[0]) for r in lines if len(r)>=7 and r[4]]
    need(len(real)==80 and dict(real)==dict(io),"wrong package ports")
    expected=read(REF/"src/io_v8.fdc")
    rates=dict(RATE)
    if speedy:
        need(expected.count("-period {17.857}")==2,"camera periods")
        expected=expected.replace("-period {17.857}","-period {12.755}")
        rates.update(cam1_pclk=1000./12.755,cam2_pclk=1000./12.755)
    need(fdc==expected and set(CLOCKS)==set(rates),"constraints changed")
    clocks,parts,met=sta(timing,util,CLOCKS,rates)
    endpoints=worst(timing)
    for k in CLOCKS:need(abs(endpoints[k]["slack"]-clocks[k]["wns"])<=.0011,"worst endpoint mismatch")
    pins=extract(timing,dict(clocks=clocks))
    # The routed label 'srl' is not sufficient evidence of shift-RAM.
    # Inspect the actual mapped cells of the four Gray pointer stages.
    raw=read(netlist)
    cells=registered_bus(raw)
    groups=[m for m in re.split(r"^module ",raw,flags=re.M) if m.startswith("contest_queue_v")]
    need(len(groups)==1,"queue netlist")
    names=re.findall(r"^[ \t]+GTP_DFF\w*\s+.*?\\([wr]s[12]\[\d+\])\s+\(",groups[0],re.M)
    wanted={f"{p}{n}[{b}]" for p in ("ws","rs") for n in (1,2) for b in range(6)}
    missing=sorted(wanted-set(names))
    drc=[s for s in log.splitlines() if re.match(r"^(?:E:|C: DRC-|W: Adm-40(?:88|96))",s)]
    remain=[s for s in drc if not (s.startswith("C: DRC-2024:") and "sda_tri" in s and "i2c_master.v" in s)]
    delays={k:len(re.findall("^"+k+r"\s",fdc,re.M)) for k in ("set_input_delay","set_output_delay")}
    unknown=sorted(set(re.findall(r"Timing-4086: Port '([^']+)'",log)))
    gates=dict(physical_timing=bool(met),cdc_dff=not missing,ports=True,
               warnings=not remain and "Adm-4096" not in log+synthesis,
               lut=parts["lut"]<=119850 and parts["lutm"]==0,grid=parts["grid"]<=332,apm=363<=parts["apm"]<=518)
    return dict(name=d.name,reference=False,registered_video=cells,seed=seed,clocks=clocks,worst=endpoints,resources=parts,
                delays=delays,unconstrained=unknown,warning_review=drc,gray_dff_count=len(names),missing=missing,
                gates=gates,internal_pass=all(gates.values()),external_pass=None,pins=pins,
                field_verified=False,files={p.relative_to(d).as_posix():sha(p) for p in sources},
                parser=sha(Path(__file__)))
