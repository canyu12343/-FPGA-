"""Read implemented PDS projects and check exact physical pin/RTL correspondence; never program a board."""
import argparse,json,re
from pathlib import Path
from report_depth import saved,read,rel,V9
from report_io import need,sha,text,ROOT,SIM,PIN,directory,RATE
from check_contest_stream import SMOKE,inputs
from dot_worker import table

OBJS={"contest":("contest_board_v9",80,45),"live":("contest_board_v9",80,47),"sync":("dual_uart_sync_v9",43,18)}
OBJS["gbe"]=OBJS["live"]
BOARDS=ROOT/"hardware/pds_board_vga64"


def sta(rtr,ror,clocks):
    out={}
    for name in clocks:
        matches=re.findall(r"^ *"+re.escape(name)+r"\s+([\d.]+) MHz\s+([\d.]+) MHz\s+([\d.]+)\s+([\d.]+)\s+([-\d.]+)\s*$",rtr,re.M)
        need(len(matches)==1,"missing fmax "+name)
        target,fmax,period,minimum,slack=map(float,matches[0])
        need(abs(target-RATE[name])<.002 and abs(1000/period-target)<.002,"clock frequency "+name)
        out[name]=dict(target=target,fmax=fmax,period=period,minimum=minimum,wns=slack,checks={})
    for corner in ("Slow","Fast"):
        for kind in ("Setup","Hold","Minimum Pulse Width"):
            key=f"{kind} Summary({corner} Corner):"
            block=rtr.split(key,1)[1].split("====",1)[0]
            for name in clocks:
                m=need(re.search(r"^ *"+re.escape(name)+rf"\s+(?:{name}\s+)?([+\d.-]+)\s+([+\d.-]+)\s+(\d+)\s+(\d+)\s*$",block,re.M),key+name)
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


def snapshot(d,kind):
    top,pads,nsrc=OBJS[kind]
    path=BOARDS/("contest_live_v9" if kind=="live" else kind+"_v9")
    fdc=PIN if kind!="sync" else path/"sync_v9.fdc"
    sources=[ROOT/n for n in text(path/"sources.txt").splitlines() if n.strip()]
    need(len(sources)==nsrc and len(set(f.name for f in sources))==nsrc,"source count")
    if kind=="gbe":
        from test_phy_negotiated import checked as phy_check
        phy=read(d/"phy_test.json")
        prior=text(BOARDS/"contest_live_v9/sources.txt").splitlines()
        expected=[ROOT/n.replace("/io_v8/phy_v8.v","/gbe_v9/phy_v8.v") for n in prior]
        need(sources==expected and path/"phy_v8.v" in sources,"changed another live module")
        receipt=V9/(phy["project"]+".json")
        need(phy==phy_check(receipt) and sha(receipt)==sha(d/"phy_test.json") and
             sha(path/"phy_v8.v")==phy["src"][rel(path/"phy_v8.v")],"untested negotiated PHY")
    allfiles=[*sources,fdc,path/"build.tcl",path/"build.ps1",path/"sources.txt"]
    manifest=saved(d)
    profile=None
    if kind!="sync":
        allfiles.extend((ROOT/"verification/v9_verify/build_depth_profile.py",ROOT/"software/host_pc/calibration_pack_v9.py",
                         ROOT/"verification/sim_python/calib_and_lut.py"))
        profile=read(d/"src/depth_profile.json")
        h=text(d/"src/depth_profile.vh").splitlines()
        need((d/"src/grid_boot.hex").as_posix() in h[-1],"mismatched grid path")
        if profile["mode"]=="diagnostic_identity":
            head,rom=table(profile["swap"])
            need(h[:-1]==head.splitlines()[:-1] and text(d/"src/grid_boot.hex").splitlines()==rom.splitlines()
                 and not profile["wire_id"] and not profile["camera"],"diagnostic profile")
            need(profile["params"]["BUF_ROWS"]==16 and profile["epoch"]==1,"simulation profile")
            smoke=inputs(SIM/SMOKE)
            for k,f in smoke.items():
                if kind in ("live","gbe") and k in {"contest_path_v9.v","contest_board_v9.v","sources.txt"}:continue
                if k.endswith(".v") or k in ("grid_boot.hex","depth_profile.json","sources.txt"):
                    need(manifest[k]==f,"simulation differs "+k)
        else:
            need(profile["mode"]=="physical" and profile["wire_id"] and profile["camera"],"profile type")
        if kind in ("live","gbe"):
            from test_pair_boundary import check_sources
            check_sources()
            need(profile["wire_id"]!=0xFADE0001,"simulation-only id")
        allfiles.extend(d/"src"/k for k in ("depth_profile.vh","grid_boot.hex","depth_profile.json"))
    need(set(manifest)=={f.name for f in allfiles},"unexpected snapshot")
    for f in allfiles:need(manifest[f.name]==sha(f),"different file "+rel(f))
    constraints=text(fdc)
    pins=re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",constraints)
    need(len(pins)==len(dict(pins))==len(set(v for k,v in pins))==pads,"duplicate pin map")
    need(not re.search("^set_false_path.*get_clocks",constraints,re.M),"broad false path")
    clocks=re.findall(r"^create_clock -name \{(\w+)\}",constraints,re.M)
    need(set(clocks)==set(RATE)-{"pix74","mac125"} and len(clocks)==3,"primary clocks")
    generated=re.findall(r"^create_generated_clock -name \{(\w+)\}",constraints,re.M)
    # ref40 is an intermediate PLL reference with no fabric data endpoints.
    need(generated==(["pix74","ref40","mac125"] if kind!="sync" else []),"generated clocks")
    clocks.extend(n for n in generated if n!="ref40")
    return manifest,profile,dict(pins),clocks,constraints


def verify(name):
    kind=name.split("_")[0]
    top,pads,_=OBJS[kind]
    d=directory(name,kind+"_pds")
    src,profile,pins,clocks,constraints=snapshot(d,kind)
    status=text(d/"status.log")
    log=text(d/"build.log")
    need("PDS internal timing pass=" in status,"unfinished")
    seed,=re.findall("^"+kind.upper()+r"_V9_PLACE_SEED (\d+)\s*$",log,re.M)
    need(re.findall(r"\bseed=(\d+)\b",status)==[seed],"placement seed mismatch")
    power=d/"prj_tasks/pnr_1/place_route"/(top+"_pnr.adf")
    place=power.parent
    p=place.parent
    bit=p/"generate_bitstream"/(top+".sbit")
    timing=p/"report_timing"/(top+".rtr")
    route=place/(top+".ror")
    actual=place/(top+"_prr_route_optimize.prt")
    synth=d/"prj_tasks/syn_1/synthesize"/(top+".snr")
    paths=[d/"build.log",d/"build.err",d/"status.log",d/"hashes.csv",synth,timing,route,power,actual,place/"ports_defalut_attribute.txt"]
    if kind=="gbe":paths.append(d/"phy_test.json")
    used=[line.split("|") for line in text(actual).splitlines()]
    pairs=[(row[4],row[0]) for row in used if len(row)>=7 and row[4]]
    need(len(pairs)==pads and dict(pairs)==pins,"actual pin map mismatch")
    rtr,ror,snr=map(text,[timing,route,synth])
    ck,res,met=sta(rtr,ror,clocks)
    warning=sorted(set(re.findall(r"Timing-4086: Port '([^']+)'",log)))
    drc=[l for l in log.splitlines() if re.match(r"^(?:E:|C: DRC-|W: Adm-40(?:88|96))",l)]
    residual=[l for l in drc if not (l.startswith("C: DRC-2024:") and "sda_tri" in l and "i2c_master.v" in l)]
    gates=dict(seed_and_snapshot=True,actual_pins=True,clock_met=met,build_complete=kind.upper()+"_V9_COMPLETE" in log and
      "pass=True rc=0" in status,bit=bit.is_file() and bit.stat().st_size==9188552,
      warnings=not residual and "Adm-4096" not in snr and "E:" not in text(d/"build.err"),
      lut=res["lut"]<=119850 and not res["lutm"],drm=res["grid"]<=332,
      apm=(363<=res["apm"]<=518 if kind!="sync" else res["apm"]<=518))
    io_delays={key:len(re.findall("^"+key+r"\s",constraints,re.M)) for key in ("set_input_delay","set_output_delay")}
    return dict(project=name,top=top,seed=int(seed),sources=src,calib_id=profile["wire_id"] if profile else None,
         physical_tested=False,external_timing_verified=False,clocks=ck,resources=res,pin_count=len(pins),pins=pins,
         unconstrained_ports=warning,io_delays=io_delays,drc=drc,gates=gates,internal_pass=all(gates.values()),
         bit=rel(bit) if bit.is_file() else None,sha256=sha(bit) if bit.is_file() else None,
         evidence={rel(p):sha(p) for p in paths})


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("name")
    cli.add_argument("--check",action="store_true")
    a=cli.parse_args()
    b=verify(a.name)
    fn=V9/("route_"+a.name+".json")
    if a.check or fn.exists():need(read(fn)==b,"receipt mismatch")
    else:
        with fn.open("x",encoding="utf8") as f:json.dump(b,f,indent=2,ensure_ascii=False)
    print(fn,b["gates"],b["resources"])
    print({k:(v["fmax"],v["wns"],min(t["slack"] for t in v["checks"].values())) for k,v in b["clocks"].items()})
    print("I/O delays",b["io_delays"],"missing constraints",len(b["unconstrained_ports"]),"DRC",len(b["drc"]))
    if not b["internal_pass"]:raise SystemExit(2)

if __name__=="__main__":main()
