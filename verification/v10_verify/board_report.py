"""Physical pin, all-corner timing and CDC-cell evidence. No external limits assumed."""
from board_stage import ROOT,BASE,sha,read,need,job,receipt,REF,Path,sys,re,json
sys.path.insert(1,str(ROOT/"verification/v9_verify"))
from report_station_pds import sta,RATE
from check_pin_times import extract
OUT=ROOT/"board_test_kit/results_v10/timing"
CLOCKS=("clk_27m","cam1_pclk","cam2_pclk","pix74","mac125")

def worst(rtr):
    paths={}
    for block in rtr.split("Startpoint  :")[1:]:
        if not re.search(r"Path Type\s*:\s*max \(slow corner\)",block):continue
        clk=re.search(r"Path Group\s*:\s*(\S+)",block)[1]
        if clk not in CLOCKS:continue
        start=block.splitlines()[0].strip()
        end=re.search(r"Endpoint\s*:\s*(\S+)",block)[1]
        levels=re.search(r"Logic Levels:\s*(\d+)",block)
        slack=re.search(r"Slack\s*\(\w+\)\s*([+\d.-]+)",block)
        need(levels and slack,"unknown critical path")
        val=dict(start=start,end=end,levels=int(levels[1]),slack=float(slack[1]))
        if clk not in paths or paths[clk]["slack"]>val["slack"]:paths[clk]=val
    need(set(paths)==set(CLOCKS),"incomplete critical path detail")
    return paths

def validate(d,reference=False):
    base="contest_board_v9"
    p=d/"prj_tasks/pnr_1"
    syn=d/"prj_tasks/syn_1/synthesize"
    report=p/"report_timing"/(base+".rtr")
    route=p/"place_route"/(base+".ror")
    actual=route.parent/(base+"_prr_route_optimize.prt")
    summary=syn/(base+".snr")
    netlist=syn/(base+"_syn.vm")
    sources=[report,route,actual,summary,netlist,d/"build.log",d/"status.log",d/"src/io_v8.fdc"]
    if not reference:
        meta=receipt(d)
        sources.append(d/"source.json")
    log=read(d/"build.log")
    status=read(d/"status.log")
    seeds=re.findall(r"^GBE_V9_PLACE_SEED (\d+)\s*$",log,re.M)
    need(len(seeds)==1,"placement seed")
    seed=int(seeds[0])
    if not reference:
        need(meta["seed"]==seed and "V10_BOARD_TIMING_COMPLETE" in log and
             "DONE "+d.name in status,"unfinished")
    timing,util,synthesis=map(read,(report,route,summary))
    fdc=read(d/"src/io_v8.fdc")
    io=re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",fdc)
    need(len(io)==len(dict(io))==len(set(v for k,v in io))==80,"duplicate pins")
    lines=[r.split("|") for r in read(actual).splitlines()]
    real=[(r[4],r[0]) for r in lines if len(r)>=7 and r[4]]
    need(len(real)==80 and dict(real)==dict(io),"wrong package ports")
    need(fdc==read(REF/"src/io_v8.fdc") and set(CLOCKS)==set(RATE),"constraints changed")
    clocks,parts,met=sta(timing,util,CLOCKS)
    endpoints=worst(timing)
    for k in CLOCKS:need(abs(endpoints[k]["slack"]-clocks[k]["wns"])<=.0011,"worst endpoint mismatch")
    pins=extract(timing,dict(clocks=clocks))
    # The routed label 'srl' is not sufficient evidence of shift-RAM.
    # Inspect the actual mapped cells of the four Gray pointer stages.
    raw=read(netlist)
    groups=[m for m in re.split(r"^module ",raw,flags=re.M) if m.startswith("contest_queue_v")]
    need(len(groups)==1,"queue netlist")
    names=re.findall(r"^[ \t]+GTP_DFF\w*\s+.*?\\([wr]s[12]\[\d+\])\s+\(",groups[0],re.M)
    wanted={f"{p}{n}[{b}]" for p in ("ws","rs") for n in (1,2) for b in range(5)}
    missing=sorted(wanted-set(names))
    drc=[s for s in log.splitlines() if re.match(r"^(?:E:|C: DRC-|W: Adm-40(?:88|96))",s)]
    remain=[s for s in drc if not (s.startswith("C: DRC-2024:") and "sda_tri" in s and "i2c_master.v" in s)]
    delays={k:len(re.findall("^"+k+r"\s",fdc,re.M)) for k in ("set_input_delay","set_output_delay")}
    unknown=sorted(set(re.findall(r"Timing-4086: Port '([^']+)'",log)))
    gates=dict(physical_timing=bool(met),cdc_dff=not missing,ports=True,
               warnings=not remain and "Adm-4096" not in log+synthesis,
               lut=parts["lut"]<=119850 and parts["lutm"]==0,grid=parts["grid"]<=332,apm=363<=parts["apm"]<=518)
    return dict(name=d.name,reference=reference,seed=seed,clocks=clocks,worst=endpoints,resources=parts,
                delays=delays,unconstrained=unknown,warning_review=drc,gray_dff_count=len(names),missing=missing,
                gates=gates,internal_pass=all(gates.values()),external_pass=None,pins=pins,
                field_verified=False,files={p.relative_to(d).as_posix():sha(p) for p in sources},
                parser=sha(Path(__file__)))

def run(name):
    if name.startswith("gbe_pds_"):
        need(name in ("gbe_pds_20261220_201058_828","gbe_pds_20261220_231400_003","gbe_pds_20261220_231413_048"),"unapproved path")
        return validate(REF.parent/name,True)
    return validate(job(name))
if __name__=="__main__":
    for name in sys.argv[1:]:
        if name=="--save":continue
        row=run(name)
        print(name,row["gates"],row["resources"],len(row["unconstrained"]))
        print(*(f"{k}={c['wns']:+.3f}" for k,c in row["clocks"].items()))
        print("Hold",min(x["slack"] for c in row["clocks"].values() for k,x in c["checks"].items() if "Hold" in k),row["pins"]["summary"])
        if "--save" in sys.argv:
            OUT.mkdir(exist_ok=True,parents=True)
            p=OUT/(name+".json")
            b=(json.dumps(row,sort_keys=True,indent=2)+"\n").encode()
            if p.is_file():need(b==p.read_bytes(),"conflict")
            else:
                with p.open("xb") as out:out.write(b)
