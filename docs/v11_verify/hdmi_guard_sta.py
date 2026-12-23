"""Routed guard checks. No claim about which sampling edge the sink uses."""
from optical_gate import Path,need,read,sha,re
from display_sta import sta,extract,CLOCKS,worst,REF,RATE
from hdmi_guard_build import pads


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
        d0=f"first[{m[1]}]" if m else "1'b0"
        d1=f"second[{m[1]}]" if m else "1'b1"
        expected=dict(Q="nt_"+name,CE="1'b1",RS="1'b0",CLK="pix",D0=d0,D1=d1)
        need(len(wires)==6 and dict(wires)==expected,"unexpected DDR source "+name)
        cells[name]=expected
    need(set(cells)==set(ports+["pix_clk"]),"incomplete DDR video pad set")
    return cells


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
    need(re.fullmatch(r"guard(?:30|42)_\d{8}_\d{6}_\d{6}_s[123]",d.name),"display run")
    need(all(p.resolve()==p for p in sources),"linked evidence")
    speedy=d.name.startswith("guard42_")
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
    expected=pads(expected)
    need(fdc==expected and set(CLOCKS)==set(rates),"constraints changed")
    clocks,parts,met=sta(timing,util,CLOCKS,rates)
    endpoints=worst(timing)
    for k in CLOCKS:need(abs(endpoints[k]["slack"]-clocks[k]["wns"])<=.0011,"worst endpoint mismatch")
    pins=extract(timing,dict(clocks=clocks))
    # Phase 0 launches on pix_clk falling and phase 1 launches on rising.
    # C2O bounds allow for extrema of either launch edge. Neither bound
    # accounts for the MS7210 aperture or PCB traces.
    budget=pins["summary"]
    pre=budget["video_if_rising_before_ps"]
    post=budget["video_if_rising_after_ps"]
    need(min(pre,post)>0,"no half-cycle sampling window")
    pins["conditional_video"]={
        "phase0_sample_rising":dict(pre_ps=pre,post_ps=post),
        "phase1_sample_falling":dict(pre_ps=pre,post_ps=post),
        "actual_capture_edge":None,"pcb_skew_included":False}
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
