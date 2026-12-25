"""Prepare a new direct-output trial without changing its archived parent.

Keep image geometry, cadence, MAC, assignments, configuration and pin clock.
Only periphery is changed. No calling PDS, programming or opening serial ports.
"""
import argparse
import json
import re
import screen_build as normal
import swift_build as fast
from screen_build import (MAC,HEADER,HERE,PROJECTS,lf,read,dump,sha,address,datetime,
                          check,TOP,AUX,PINS,elaborate,Path)
from cloud_pins import wrapper

UART="latency_uart_v9.v"
GUARD=HERE/"hdmi_guard_v15.v"
REFERENCE=HERE.parents[1]/"hardware/vendor"/"hdmi_out"/"hdmi_ddr_top.pcf"
SLOW={f"{c}_out[{k}]" for c in "rgb" for k in range(8)}|{"de_out","hs_out"}


def project(name):
    check(re.fullmatch(r"guard(?:30|42)_\d{8}_\d{6}_\d{6}_s[123]",name),"guard run")
    d=PROJECTS/name
    check(d.resolve()==d,"linked project")
    return d


def parent(base):
    if base.startswith("screen_"):return normal,"guard30"
    check(base.startswith("swift_"),"use a screen or swift parent")
    return fast,"guard42"


def replace(data,before,after):
    check(data.count(before)==1,"unexpected source for "+str(before)[:45])
    return data.replace(before,after)


def pads(before):
    """Use exactly the 26 slow pins in the kit's factory 720/1080 design."""
    ref=lf(read(REFERENCE)).decode("ascii",errors="ignore")
    for pin in sorted(SLOW|{"pix_clk","vs_out"}):
        lines=[x for x in ref.splitlines() if x.startswith("def_port {"+pin+"} ")]
        slew="SLOW" if pin in SLOW else "FAST"
        check(len(lines)==1 and "DRIVE=8 SLEW="+slew in lines[0],"drive reference")
        loc=re.search(r"LOC=(\w+)",lines[0])[1]
        tag="define_attribute {p:"+pin+"} {PAP_IO_"
        check(tag+"LOC} {"+loc+"}" in before and tag+"DRIVE} {8}" in before,"pad position")
        before=replace(before,tag+"SLEW} {FAST}",tag+"SLEW} {"+slew+"}")
    return before


def board(data):
    original=lf(data)
    top=original.decode()
    top=replace(top,normal.REPLACEMENTS[1][1],"""    wire [26:0] video;
    wire tx_oe_guard,query_ready,query_reply;
    wire [175:0] guard_frame;
    wire [7:0] tx_bus_guard;
    // G25 resets MS7200, MS7210 and Ethernet PHY0 simultaneously.
    // No serial action or HDMI retry can drive the board-wide reset.
    (* syn_preserve=1 *) reg guard_release;
    always @(posedge clk)begin
        if(rst)guard_release<=0;
        else if(por==23'd1349999)guard_release<=1;
    end
    assign rstn_out=guard_release;
    hdmi_guard_v15 hd(clk,rst,rstn_out,pix,prst,video,live,hd_scl,hd_sda,
        pix_clk,{r_out,g_out,b_out,de_out,hs_out,vs_out},hd_ok,hd_err,published,skipped,
        tx,trst,tx_en,octet,tx_oe_guard,tx_bus_guard,uart_rx,query_ready,query_reply,guard_frame);""")
    top=replace(top,".D0(tx_en),.D1(tx_en)",".D0(tx_oe_guard),.D1(tx_oe_guard)")
    top=replace(top,".D0(octet[i]),.D1(octet[i+4])",".D0(tx_bus_guard[i]),.D1(tx_bus_guard[i+4])")
    top=replace(top,"status_cam,region);","status_cam,region,query_reply,guard_frame,query_ready);")
    out=top.encode()
    check(wrapper(out)==wrapper(original),"sensor, clock, engine or ingress drift")
    return out


def latency(data):
    # Preserve the original traffic, CRC and freshness path. A requested
    # diagnostic reply is strictly lower priority than all other channels.
    s=lf(data).decode()
    s=replace(s,"[175:0] camera,region\n);","""[175:0] camera,region,
    input wire q_valid,input wire [175:0] q_data,output wire q_ready
);""")
    s=replace(s,"    reg [175:0] camera_slot;","""    reg [175:0] camera_slot,diagnostic;
    reg have_query;
    assign q_ready=!have_query;""")
    s=replace(s,"have_region<=0;region_overwrite<=0;","have_region<=0;region_overwrite<=0;have_query<=0;")
    s=replace(s,"""                end
            end
            if(sample)begin report<=telemetry;""","""            end else if(have_query)begin
                stream<=diagnostic;left<=22;tail<=2;out_crc<=16'hffff;have_query<=0;
                end
            end
            if(q_valid && q_ready)begin diagnostic<=q_data;have_query<=1;end
            if(sample)begin report<=telemetry;""")
    return s.encode()


def render(d,ip,mac,base):
    src,kind=parent(base)
    check(d.name.startswith(kind+"_"),"wrong cadence")
    p=src.project(base)
    rec,geom,grid=src.verify(base,ip,mac)
    files={n:read(p/"src"/n) for n in rec["files"]}
    files[TOP]=board(files[TOP])
    files[PINS]=pads(lf(files[PINS]).decode()).encode()
    files[AUX]+=b"\n"+lf(read(GUARD))
    files[UART]=latency(files[UART])
    files[HEADER]=files[HEADER].replace((p/"src").as_posix().encode(),(d/"src").as_posix().encode())
    hashes={k:sha(v) for k,v in files.items()}
    changed={k for k in hashes if hashes[k]!=rec["files"][k]}
    check(changed-{HEADER}=={TOP,AUX,PINS,UART} and len(SLOW)==26,"unexpected source changes")
    result=dict(rec,mode=kind+"_display",display_parent=base,files=hashes,
        display_assembly=sha(read(p/"assembly.json")),display_assembler=rec["assembler"],
        assembler=sha(lf(read(Path(__file__)))),pad_reference=sha(lf(read(REFERENCE))),
        panel=sha(lf(read(GUARD))),slow_data=sorted(SLOW))
    return files,result,geom,grid


def verify(run,ip,mac):
    d=project(run)
    raw=read(d/"assembly.json")
    _,r,geom,grid=render(d,ip,mac,json.loads(raw)["display_parent"])
    check(dump(r)==raw and {f.name:sha(read(f)) for f in (d/"src").iterdir()}==r["files"],
          "guard manifest changed")
    return r,geom,grid


def stage(base,seed):
    ip,mac=address()
    name=parent(base)[1]+"_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+str(seed)
    d=project(name)
    a,r,_,_=render(d,ip,mac,base)
    (d/"src").mkdir(exist_ok=False,parents=True)
    print(name,flush=True)
    for key,b in a.items():
        with (d/"src"/key).open("xb") as f:f.write(b)
    with (d/"assembly.json").open("xb") as f:f.write(dump(r))
    elaborate(d)
    verify(name,ip,mac)
    print("READY",name,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("run")
    p.add_argument("--stage",type=int,choices=[1,2,3])
    a=p.parse_args()
    if a.stage:stage(a.run,a.stage)
    else:
        verify(a.run,*address())
        print("VERIFIED",a.run)
