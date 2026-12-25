"""Reconcile power with the exact routed image and five clocks. Estimates only."""
from dev_pixels import ROOT,WORK,RESULTS as OUT,Path,get,require as need,sha,sys,re,json
sys.path.insert(1,str(ROOT/"verification/v9_verify"))
from report_power import rows, hashes, text
import argparse

def parse(name):
    need(re.fullmatch(r"power_\d{8}_\d{6}_\d{3}",name),"power directory")
    d=WORK/name
    need(d.resolve()==d,"linked path")
    need("POWER report produced=True rc=0" in text(d/"status.log"),"incomplete")
    s=text(d/"power.log")
    need("OSC9_POWER_DONE" in s and "Process \"Report Power\" done." in s and
         not re.search(r'^E:|Process "(?:Compile|Synthesize|Place|Route)" started',s,re.M),"incorrect run")
    inp=hashes(d/"implementation.csv",ROOT/".sim_out")
    staged=hashes(d/"hashes.csv",d)
    need(set(staged)=={"estimate.tcl","power_optics.ps1","final_pnr.adf"},"files")
    need(len(inp)==3,"implementation")
    top="contest_board_v9"
    db=inp[top+"_pnr.adf"]
    project=db.parents[3]
    pnr=project/"prj_tasks/pnr_1"
    need(db==pnr/"place_route"/(top+"_pnr.adf") and inp[top+".rtr"]==pnr/"report_timing"/(top+".rtr")
         and inp[top+".ror"]==pnr/"place_route"/(top+".ror"),"mixed implementation")
    need(sha(db)==sha(staged["final_pnr.adf"]),"post-route copy")
    timing=text(inp[top+".rtr"])
    need("All Constraints Met" in timing,"timing")
    need(project.parent==ROOT/".sim_out/pds_v10" and project.resolve()==project and
         re.fullmatch(r"(optical|scene|light|bus|preview|resync|rebuild|axial|cloud)_\d{8}_\d{6}_\d{6}_s[123]",project.name),"unknown project")
    receipt=OUT/"timing"/(project.name+".json")
    report=get(receipt)
    need(report["run"]==project.name and report["pass_internal"] and report["epoch"] in (92,93,94,95,96,97,98,99)
         and report["sha"]==sha(Path(report["file"])) and "START "+project.name in text(d/"status.log"),
         "unknown route")
    need((report["epoch"]==99)==project.name.startswith("cloud_"),"cloud collection mismatch")
    for k,h in report["sta"]["files"].items():
        need(sha(project/k)==h,"route changed "+k)
    rates={float(c["target"]) for c in report["sta"]["clocks"].values()}
    need(len(report["sta"]["clocks"])==5,"clock tree")
    freq_rows={float(a) for a in re.findall(r"\s([\d.]+) MHz\s+[\d.]+ MHz",timing)}
    need(all(any(abs(k-r)<.002 for r in freq_rows) for k in rates),"timing rates")
    base=d/"prj_tasks/pnr_1/report_power"/top
    ppr,ppf,pps=[base.with_suffix("."+ext) for ext in ("ppr","ppf","pps")]
    raw=text(ppr)
    detail=text(ppf)
    need("2025.2" in raw and "211867" in raw and staged["final_pnr.adf"].as_posix() in raw,"version and DB")
    device,=rows(detail,"Device Settings")
    need([device[k] for k in ("family","device","package","speedgrade")]==["Logos2","PG2L200H","FBB676","-6"],"part")
    environment,=rows(detail,"Environment")
    settings,=rows(detail,"Default Activity Rate")
    power,=rows(detail,"Power Summary")
    total=float(power["total_on_chip_power"])
    static=float(power["static_power"])
    logic={i["cell"]:float(i["power"]) for i in rows(detail,"Logic Device Summary")}
    hierarchy=rows(detail,"Power Hierarchy Summary")
    need(hierarchy[0]["module_name"]==top,"wrong top")
    dyn=float(hierarchy[0]["utilization"])
    need(total>static>0 and abs(total-dyn-static)<.0001 and abs(sum(logic.values())-dyn)<.0001,"power accounting")
    line=raw.split("|Total On Chip Power",1)[1]
    numbers=[float(x) for x in re.findall(r"\|\s*([\d.]+)\s*(?=\|)",line)[:3]]
    need(len(numbers)==3 and max(abs(a-b) for a,b in zip(numbers,(total,static,float(power["external_power"]))))<.00055,"summary")
    clocks=[dict(name=c["name"],MHz=float(c["freq"]),fanout=int(c["fanout"])) for c in rows(detail,"Clock") if "freq" in c]
    # Both DVP domains have the same target. Match clock multisets one to one
    # so a missing eye cannot be hidden by the surviving 56 MHz clock.
    targets=sorted(float(c["target"]) for c in report["sta"]["clocks"].values())
    actual=sorted(c["MHz"] for c in clocks)
    rate_match=(len({c["name"] for c in clocks})==len(actual)==len(targets)==5 and
                all(abs(a-t)<.003 for a,t in zip(actual,targets)))
    matching=[]
    for prefix in ("ad_census7_","sgm_5path_","zncc11_refine_"):
        q=[(v["module_name"],float(v["utilization"])) for v in hierarchy if v["module_name"].startswith(prefix)]
        need(len(q)==1,prefix+" hierarchy")
        matching+=q
    extra={}
    if report["epoch"]==99:
        cloud=[float(v["utilization"]) for v in hierarchy if v["module_name"].startswith("xyz8_v12")]
        extra.update(xyz8_module_count=len(cloud),xyz8_dynamic_w=cloud[0] if len(cloud)==1 else None)
    files=[d/k for k in ("status.log","power.log","power.err","hashes.csv","implementation.csv")]
    files+=[receipt,ppr,ppf,pps,*inp.values(),*staged.values()]
    return dict(**extra,project=project.relative_to(ROOT).as_posix(),estimate=name,top=top,
        measured=False,activity="PDS default propagation, no waveform",device=device,thermal=environment,activity_settings=settings,
        confidence=rows(detail,"Confidence Level Details"),clocks=clocks,expected_mhz=sorted(rates),clock_rates_verified=rate_match,
        total_chip_w=total,static_w=static,dynamic_w=dyn,category_w=logic,block_estimates_w=dict(matching),
        matching_dynamic_subtotal_w=round(sum(p for _,p in matching),7),
        sha256={p.relative_to(ROOT).as_posix():sha(p) for p in files})


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("estimate")
    parser.add_argument("--check",action="store_true")
    a=parser.parse_args()
    data=parse(a.estimate)
    out=OUT/(a.estimate+".json")
    if a.check or out.exists():need(json.loads(text(out))==data,"power receipt mismatch")
    else:
        with out.open("x",encoding="utf8") as f:json.dump(data,f,indent=2)
    print(out)
    print({k:data[k] for k in ("clock_rates_verified","total_chip_w","static_w","dynamic_w","matching_dynamic_subtotal_w")})
    if not data["clock_rates_verified"]:raise SystemExit(2)
