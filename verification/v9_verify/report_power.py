"""Check a post-route PDS 2025.2 estimate against the actual implementation and clock rows.
No board connection, no synthesis, no measured-power claim.
"""
from pathlib import Path
import re,math,argparse,csv,json
from report_io import ROOT,SIM,sha,text,need,directory,RATE
OUT=ROOT/"verification/board_test_kit/results_v9"


def rows(s,table):
    block=s.split('(Table title="'+table+'"',1)[1].split("(Table title=",1)[0]
    data=[]
    for line in block.splitlines():
        if line.strip().startswith(("(Row ","(SubRow ")):
            pairs=re.findall(r'(\w+)\((".*?"|[^()"\s]+)\)',line)
            data.append({key:val.strip('"') for key,val in pairs})
    return data


def hashes(csvfile,base):
    paths={}
    for row in csv.DictReader(text(csvfile).splitlines()):
        p=Path(row["Path"]).resolve(strict=True)
        need(row["Algorithm"]=="SHA256" and p.is_relative_to(base) and p.name not in paths,"bad SHA entry")
        paths[p.name]=p
        need(row["Hash"].lower()==sha(p),p.name)
    return paths


def parse(name):
    tag=re.fullmatch(r"power_(ii1|sync|contest|live|gbe)_\d{8}_\d{6}_\d{3}",name)
    need(tag,"power directory")
    target=tag[1]
    d=directory(name,"power_"+target)
    need("POWER report produced=True rc=0" in text(d/"status.log"),"incomplete")
    s=text(d/"power.log")
    need("OSC9_POWER_DONE" in s and "Process \"Report Power\" done." in s and
         not re.search(r'^E:|Process "(?:Compile|Synthesize|Place|Route)" started',s,re.M),"incorrect run")
    inp=hashes(d/"implementation.csv",ROOT/".sim_out")
    staged=hashes(d/"hashes.csv",d)
    need(set(staged)=={"estimate.tcl","power_v9.ps1","final_pnr.adf"},"files")
    need(len(inp)==3,"implementation")
    top="v6_top_inst" if target=="ii1" else "dual_uart_sync_v9" if target=="sync" else "contest_board_v9"
    db=inp[top+"_pnr.adf"]
    project=db.parents[3]
    pnr=project/"prj_tasks/pnr_1"
    need(db==pnr/"place_route"/(top+"_pnr.adf") and inp[top+".rtr"]==pnr/"report_timing"/(top+".rtr")
         and inp[top+".ror"]==pnr/"place_route"/(top+".ror"),"mixed implementation")
    need(sha(db)==sha(staged["final_pnr.adf"]),"post-route copy")
    timing=text(inp[top+".rtr"])
    need("All Constraints Met" in timing,"timing")
    if target=="ii1":
        need(project==ROOT/".sim_out/pds_v9/20261220_120744_850/720p96_ii1_v7_s1_9p500ns","II=1 core")
        rates={1000/9.5}
    else:
        need(project.parent==SIM and project.name.startswith(target+"_pds_"),"board")
        report=json.loads(text(OUT/("route_"+project.name+".json")))
        need(report["internal_pass"] and report["top"]==top,"route receipt")
        rates={RATE[k] for k in report["clocks"]}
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
    rate_match=all(any(abs(c["MHz"]-r)<.003 for c in clocks) for r in rates)
    matching=[]
    for prefix in ("ad_census7_","sgm_5path_","zncc11_refine_"):
        q=[(v["module_name"],float(v["utilization"])) for v in hierarchy if v["module_name"].startswith(prefix)]
        if target!="sync":need(len(q)==1,prefix+" hierarchy")
        matching+=q
    files=[d/k for k in ("status.log","power.log","power.err","hashes.csv","implementation.csv")]
    files+=[ppr,ppf,pps,*inp.values(),*staged.values()]
    return dict(project=project.relative_to(ROOT).as_posix(),estimate=name,top=top,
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
