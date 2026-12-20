"""Board timing checklist from routed pin tables. Never signs off external links.
All intervals and shifts in picoseconds. Positive output shift is a later sample.
DVP parameters describe the ACTUAL stable input window at the FPGA package,
after camera setup/hold, PCB skew, jitter, trace and duty-cycle effects.
"""
from check_pin_times import audit,need,read,sha,text,V9,ROOT
from report_station_pds import verify,SIM
from pathlib import Path
import argparse,json,math,re

# MES2L676-200HP v1.2, physical PDF pp. 29,30,38,39,40. RSTN_OUT is shared.
PADS=dict(rstn_out="G25",mdc="A25",mdio="E21",txc="G16",txctl="D20",pix_clk="T24",
          hs_out="R20",vs_out="R21",de_out="N19",hd_scl="K22",hd_sda="K23")
for bus,names in (("txd","E20 B21 C21 D21"),("b_out","P19 P21 P20 M22 M21 N18 R22 T22"),
                  ("g_out","T25 P25 R25 P24 P23 N24 N23 N22"),("r_out","N21 L23 L22 L25 L24 K26 K25 P16")):
    PADS.update({f"{bus}[{k}]":v for k,v in enumerate(names.split())})
REQUIRED=("dvp_before","dvp_after","hdmi_setup","hdmi_hold","hdmi_loss","eth_setup","eth_hold",
          "eth_delay_min","eth_delay_max","eth_loss")


def checks(route,pins):
    need(route["internal_pass"] and pins["internal_pass"] and route["project"]==pins["project"] and
         pins["seed"]==route["seed"] and pins["units"]=="ps","route")
    need(len(PADS)==39 and len(set(PADS.values()))==39 and all(route["pins"][name]==p for name,p in PADS.items()),
         "manual vs pin report")
    d=SIM/route["project"]/"src"
    s=re.sub(r"\s+","",text(d/"contest_board_v9.v"))
    need(all(t in s for t in ("ethdata(.CLK(tx),.D0(octet[i]),.D1(octet[i+4])",
           "ethctl(.CLK(tx),.D0(tx_en),.D1(tx_en)","{r_out,g_out,b_out},de_out,hs_out,vs_out,",
           "assignrstn_out=por>=23'd1350000;","phy_v8phy(clk,init_rst,mdc,mdio,link,found);")),
           "transmit order or reset changed")
    ctl=re.sub(r"\s+","",text(d/"ms7210_v8.v"))
    need("bits<={8'hb2,cmd[15:8],cmd[23:16],cmd[7:0]}" in ctl,"MS7210 address")
    return pins["summary"]


def worst(rows):
    need(bool(rows),"no cases")
    result={}
    names=tuple(rows[0].keys())
    for name in names:
        f=max if name.startswith("dvp_") or "above" in name else min
        result[name]=f(t[name] for t in rows)
    return result


def evaluate(row,limits):
    need(set(limits)==set(REQUIRED) and all(type(v) in (int,float) and math.isfinite(v) and v>=0 for v in limits.values()),
         "all time values in ps required")
    w=limits
    need(w["eth_delay_min"]<=w["eth_delay_max"],"inverted effective delay range")
    # eth_loss includes board uncertainty not already present in delay extrema,
    # e.g. reduction of the shortest edge-to-edge interval below 4 ns.
    return dict(
      dvp_setup=w["dvp_before"]-row["dvp_all_setup_ps"],dvp_hold=w["dvp_after"]-row["dvp_all_hold_ps"],
      hdmi_setup=row["video_if_rising_before_ps"]-w["hdmi_setup"]-w["hdmi_loss"],
      hdmi_hold=row["video_if_rising_after_ps"]-w["hdmi_hold"]-w["hdmi_loss"],
      eth_setup=w["eth_delay_min"]-row["rgmii_required_delay_above_ps"]-w["eth_setup"]-w["eth_loss"],
      eth_hold=row["rgmii_required_delay_below_ps"]-w["eth_delay_max"]-w["eth_hold"]-w["eth_loss"])


def collect(names,limits=None):
    projects={}
    roots=None
    seeds=set()
    for name in names:
        route=verify(name)
        fr=V9/("route_"+name+".json")
        fp=V9/("pins_"+name+".json")
        pins=audit(name)
        need(route==read(fr) and pins==read(fp),"receipt")
        # Every seed has a different absolute ROM filename. Compare its
        # contents and all non-generated modules exactly.
        ids={k:v for k,v in route["sources"].items() if k!="depth_profile.vh"}
        if roots is None:roots=ids
        need(ids==roots and route["seed"] not in seeds,"mixed profiles or seeds")
        seeds.add(route["seed"])
        projects[name]=dict(seed=route["seed"],route=sha(fr),pins=sha(fp),summary=checks(route,pins))
    envelope=worst([p["summary"] for p in projects.values()])
    a=envelope["rgmii_required_delay_above_ps"]
    b=envelope["rgmii_required_delay_below_ps"]
    return dict(projects=projects,manual_pin_matches=len(PADS),units="ps",envelope=envelope,
       rgmii_if_exactly_2000_no_other_costs=[2000-a,b-2000],
       assumption=limits,margins=evaluate(envelope,limits) if limits is not None else None,
       external_timing_verified=False,field_verified=False,
       notes=["Independent min/max bound loses common-clock correlation.",
       "Rising-edge MS7210 sampling is conditional.",
       "PHY internal delay has not been measured at PVT. Do not add a second delay.",
       "No user-supplied value or conditional margin confers a pass."])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("names",nargs="+")
    p.add_argument("--limits",type=Path)
    p.add_argument("--receipt",type=Path)
    o=p.parse_args()
    data=collect(o.names,read(o.limits) if o.limits else None)
    if o.receipt:
        if o.receipt.exists():need(data==read(o.receipt),"different result")
        else:
            with o.receipt.open("x") as f:json.dump(data,f,indent=2)
    print(json.dumps(data,indent=2))

