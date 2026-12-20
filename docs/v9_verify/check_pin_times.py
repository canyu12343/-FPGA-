"""Extract the actual pin-level PDS I/O tables. This is not off-chip signoff.

The launch and capture references are kept separate. No invented board delays,
timing exceptions, camera setup/hold, skew or PHY performance are applied.
"""
from report_io import ROOT,directory,text,sha,need
from report_depth import V9,rel,read,saved
from decimal import Decimal
import re,json,argparse

CORNERS=("SLOW","FAST")
DVP={cam:[*(f"{cam}_data[{k}]" for k in range(8)),cam+"_href",cam+"_vsync"] for cam in ("cam1","cam2")}
RGB=[*(f"{c}_out[{k}]" for c in "rgb" for k in range(8)),"de_out","hs_out","vs_out"]
RGMII=[*(f"txd[{i}]" for i in range(4)),"txctl"]
PORT=re.compile(r"(\w+)\s+(\w+(?:\[\d+\])?)\s+([-.\d]+)\s+\(([rf])\)\s+(SLOW|FAST)\s+"
                r"([-.\d]+)\s+\(([rf])\)\s+(SLOW|FAST)(?:\s+(\w+))?")


def ps(v):
    x=Decimal(str(v))*1000
    need(x.is_finite() and x==int(x),"picosecond precision")
    return int(x)


def rows(rtr,tag):
    need(rtr.count(tag)==1,"missing or repeated "+tag)
    s=rtr.split(tag,1)[1].splitlines()
    rules=[i for i,line in enumerate(s) if re.fullmatch("-{40,}",line.strip())]
    need(len(rules)>=3 and rules[1]<12,"table "+tag)
    table={}
    for line in s[rules[1]+1:rules[2]]:
        ref,p,a,e1,c1,b,e2,c2,internal=need(PORT.fullmatch(line.strip()),"invalid row "+line[:80]).groups()
        k=(internal or ref,p,c1)
        need(k not in table and c1==c2,"duplicate or cross-corner "+str(k))
        table[k]=(ps(a),ps(b),e1+e2,ref)
    return table


def camera(tab,cam,c):
    pads=DVP[cam]
    data={p:tab[(cam+"_pclk",p,c)] for p in pads}
    need(all(row[2:]==("rr",cam+"_pclk") for row in data.values()),"DVP edge")
    def envelope(names):
        s=max(names,key=lambda p:data[p][0])
        h=max(names,key=lambda p:data[p][1])
        a,b=data[s][0],data[h][1]
        return dict(setup_ps=a,hold_ps=b,window_ps=a+b,setup_pin=s,hold_pin=h)
    return dict(all_10=envelope(pads),data_8=envelope(pads[:8]),
                per_port={p:dict(setup_ps=row[0],hold_ps=row[1]) for p,row in data.items()})


def output(tab,clk,c,period):
    video=clk=="pix74"
    forwarded="pix_clk" if video else "txc"
    pads=RGB if video else RGMII
    data={p:tab[(clk,p,c)] for p in [*pads,forwarded]}
    for name,(a,b,edges,ref) in data.items():
        need(a>=b and ref=="clk_27m","C2O reference "+name)
        if video and name!=forwarded:need(edges=="rr","video output edge "+name)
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


def audit(name):
    base=directory(name,"gbe_pds" if name.startswith("gbe_pds_") else "live_pds")
    receipt=V9/("route_"+name+".json")
    r=read(receipt)
    rpt=base/"prj_tasks/pnr_1/report_timing/contest_board_v9.rtr"
    need(r["project"]==name and r["top"]=="contest_board_v9" and r["pin_count"]==80 and
         r["evidence"][rel(rpt)]==sha(rpt) and r["sources"]==saved(base),"raw snapshot")
    for p in [*DVP["cam1"],*DVP["cam2"],*RGMII,*RGB,"pix_clk","txc"]:
        need(p in r["pins"],"unbound pin "+p)
    raw=re.sub(r"\s+","",text(base/"src/contest_board_v9.v"))
    need("ethclock(.CLK(tx),.D0(1'b1),.D1(1'b0)" in raw and
         "video_clock(.CLK(pix),.D0(1'b0),.D1(1'b1)" in raw,"clock polarity")
    need("report_io_datasheet {true}" in text(rpt),"enable PDS I/O table")
    return dict(project=name,seed=r["seed"],route_sha256=sha(receipt),report_sha256=sha(rpt),
                internal_pass=r["internal_pass"],external_verified=False,physical_tested=False,
                units="ps",unconstrained_ports=r["unconstrained_ports"],io_delays=r["io_delays"],
                assumptions=["50% duty, no PCB skew or jitter", "no receiver setup/hold allowance",
                    "video rising-edge sampling only if confirmed", "RGMII delay external to FPGA, not measured"],
                **extract(text(rpt),r))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("name")
    cli.add_argument("--check",action="store_true")
    a=cli.parse_args()
    b=audit(a.name)
    target=V9/("pins_"+a.name+".json")
    if a.check or target.exists():need(read(target)==b,"pin evidence differs")
    else:
        with target.open("x",encoding="utf8") as f:json.dump(b,f,indent=2)
    print(target)
    print("Conditional PDS pin envelope, ps",b["summary"])
    print("Internal gates",b["internal_pass"],"External and physical verification pending")


if __name__=="__main__":main()
