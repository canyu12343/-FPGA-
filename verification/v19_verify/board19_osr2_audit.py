"""Validate signed OSR2 PDS feedback cells and inspect selected CDC structures.

The local PDS model files and generated netlist stay in the build tree.
This test never calls a programmer or a network adapter. A passing report
is supplemental evidence only, not a timing or optical acceptance gate.
"""
import argparse
from collections import Counter
from functools import lru_cache
import json
import mmap
import os
from pathlib import Path
import re

from board19_pins import OUT, check, command, create, raw, sha

HERE = Path(__file__).resolve().parent
SV = HERE / "board19_sgm_post.sv"
VM = "prj_tasks/syn_1/synthesize/contest_board_v9_syn.vm"
LIB = tuple("GTP_"+k+".v" for k in ("DFF","DFF_R","DFF_S","DFF_RE","INV","LUT6CARRY",
                                    "LUT1","LUT2","LUT3","LUT4","LUT5","LUT6","LUT6D","MUX2LUT6")) + (
    "INT_LUTMUX2_UDP.v","INT_LUTMUX4_UDP.v")
MASKS = ("b3_has_v_w","b3_d0_idx","b3_dm1_idx","b3_dp1_idx","b3_nb_ok","b3_intr_w")
CLASSES = ("Sdm-2008","Verilog-2021","Sdm-2003","Sdm-3005","Sdm-3003",
           "Timing-4086","Timing-4087","Adm-4097","DRC-2024")


def netlist(data,name):
    token=b"\nmodule "+name.encode()
    offset=data.find(token+b"\r\n")
    if offset<0:
        offset=data.find(token+b"\n")
    check(offset>=0,"missing module "+name)
    last=data.find(b"\nendmodule",offset+1)
    check(last>offset,"incomplete netlist module "+name)
    return data[offset+1:last+len(b"\nendmodule")].decode("ascii").replace("\r","")+"\n"


def wires(record):
    return {pin:net.strip() for pin,net in re.findall(r"\.(\\?\S+?)\s*\(([^()]*)\)",record)}


def regs(body):
    parsed={}
    for match in re.finditer(r"^ +GTP_DFF(\w*) +#\([^\n]+\)\s+\\?(\S+) +\(([^;]+)\);",body,re.M):
        suffix,name,ports=match.groups()
        check(name not in parsed,"duplicate netlist register "+name)
        parsed[name]=(suffix,wires(ports))
    return parsed


def row_copies(path,fl):
    # Every replicated first-pixel indication has to come from the same
    # logic. Verify the parent D, CE, reset and the duplicated decode LUTs.
    rows={p["Q"]:p["D"] for kind,p in regs(path).values()
          if kind=="_RE" and p.get("CE")==("p0_v" if fl=="f" else "rev_v_in")
          and p.get("R")==r"\engine/vision/N375" and p.get("CLK")=="nt_clk"
          and re.fullmatch(fl+r"p_rs(?:_\d+)?",p["Q"])}
    check(set(rows)=={fl+"p_rs"}|{fl+f"p_rs_{j}" for j in range(1,21)},"row replicas")
    drivers=set()
    for q in set(rows.values()):
        i=path.index(".Z ("+q+")")
        g=path[path.rindex("GTP_LUT",0,i):path.index(";",i)]
        check(g.count(".INIT(")==1 and g.count(".Z (")==1,"row LUT")
        pins=wires(g[g.index(".Z ("):])
        check(pins.pop("Z")==q,"row LUT output")
        drivers.add((g.split("#",1)[0].strip(),re.search(r"\.INIT\(([^)]+)\)",g)[1],
                     tuple(sorted(pins.items()))))
    check(len(drivers)==1,"different row cones")


def adapter(path,fl):
    row_copies(path,fl)
    suffix="fwd" if fl=="f" else "bwd"
    found=re.search(r"^ +(sgm_feedback_v6\w*) +\\gen_fb_"+suffix+r"_v6\.u_fb_"+suffix+
                    r"\s+\(([^;]+)\);",path,re.M)
    check(found is not None,"missing feedback "+suffix)
    module,ports=found.groups()
    rst=r"\engine/vision/N375"
    src=r"\engine/vision/u_sgm_fused/"
    mapped=wires(ports)
    expected=dict(out_path_vec="s1_l_vec_eff" if fl=="f" else "r_for_s5",
                  out_valid="s1_v_eff" if fl=="f" else "fb_bwd_v_w",
                  in_cost_vec=fl+"p_cost",in_p2_rep=fl+"p_p2_rep",
                  in_row_start=fl+"p_rs",in_valid=fl+"p_v",nt_clk="nt_clk")
    stimulus=dict(out_path_vec=fl+"_path",out_valid=fl+"_out",in_cost_vec="costs",
                  in_p2_rep="p2_bus",in_row_start="first",in_valid="valid",nt_clk="clk")
    expected[rst],stimulus[rst]=rst,"reset"
    for j in range(1,21):
        name=fl+f"p_rs_{j}"
        expected[src+name],stimulus[src+name]=name,"first"
    if fl=="f":
        for j in (1,2):
            name=f"s1_v_eff_{j}"
            expected[src+name],stimulus[src+name]=name,f"vcopy{j}"
    check(expected==mapped,"feedback port binding changed")
    expr=",\n".join(f"    .{k} ({v})" for k,v in stimulus.items())
    return module, f"{module} mapped_{fl}(\n{expr});\n"


def feedback(project,data):
    path=netlist(data,"sgm_5path_wta_fused")
    models=[netlist(data,"osc9_header_v12")]
    instances=[]
    for fl in ("f","r"):
        module,text=adapter(path,fl)
        part=netlist(data,module)
        check(part.count("GTP_DFF_RE ")==672 and "1'bx" not in part,"feedback cone changed")
        models.append(part)
        instances.append(text)
    s=project/"src"
    rtl=raw(s/"sgm_feedback_v6.v")
    decl=b"module sgm_feedback_v6 #("
    check(rtl.count(decl)==1,"SGM declaration")
    # Only the RTL reference gets a new top name. Both PDS modules retain
    # their original cell instances, all pin bindings and parameter values.
    rtl=rtl.replace(decl,b"module reference_feedback #(")
    source=raw(s/"sgm_5path_wta_fused.v").decode("utf8")
    indices=[]
    for name in MASKS:
        single,=re.findall(r"^ +wire +(?:\[7:0\] +)?"+name+r" *= *[^;\n]+;",source,re.M)
        indices.append(single)
    check(b"V9_DMAX=96;" in raw(s/"depth_profile.vh") and
          b".STRICT_C63(1)" in raw(s/"contest_path_v9.v") and
          b".FB_MODE_II2(0)" in raw(s/"contest_path_v9.v") and
          "parameter LOCAL_CURVE_V9 = 0" in source and
          b".LOCAL_CURVE_V9" not in raw(s/"stereo_vision_top.v"),"unsupported D96 profile")
    return {"mapped.v":"".join(models).encode(),"rtl.v":rtl,
            "indices.vh":("\n".join(indices)+"\n").encode(),
            "instances.vh":"".join(instances).encode(),"check.sv":raw(SV)}


def simulate(out,files,oss,library):
    for name,body in files.items():
        create(out/name,body)
    env=dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    command([oss/"bin/iverilog.exe","-g2012","-s","GRS_INST","-s","board19_sgm_post",
             "-o","check.vvp",*[library/n for n in LIB],"mapped.v","rtl.v","check.sv"],
            out,env,out/"compile.log")
    check(not raw(out/"compile.log").strip(),"unexpected feedback compiler message")
    command([oss/"bin/vvp.exe","check.vvp"],out,env,out/"result.txt")


def compare(out,files):
    for name,body in files.items():
        check(raw(out/name)==body,"modified post-synthesis vector "+name)
    check(not raw(out/"compile.log").strip(),"unexpected compiler message")
    trace=raw(out/"result.txt").decode().splitlines()
    check(trace[0].startswith("PASS ") and all("finish called" in i for i in trace[1:]),"post-synthesis result")
    stats={k:int(v) for k,v in re.findall(r"(\w+)=(\d+)",trace[0])}
    check(stats["headers"]==514 and stats["ticks"]==768 and stats["masks"]==49664 and stats["interior"]==8930
          and stats["valid"]+stats["stalls"]+stats["reset"]==768 and stats["reset"]==3 and
          stats["rows"]>=96 and stats["max"]==107 and min(stats["left"],stats["right"])>=95
          and min(stats["wide"],stats["cap"],stats["stalls"])>0,"feedback coverage")
    return dict(stats=stats,feedback_lane_comparisons=2*96*768,
                files={f:sha(raw(out/f)) for f in (*files,"compile.log","check.vvp","result.txt")})


def expect(regs,name,kind,**nets):
    check(regs.get(name)==(kind,nets),"wrong register wiring "+name)


def chain(regs,bus,src,clk,rst,kind="R",destination=None):
    for i in range(3):
        output=f"{bus}[{i}]"
        q=destination if destination is not None and i==2 else output
        expect(regs,output,"_"+kind,Q=q,CLK=clk,D=src,**{kind:rst})
        src=output


def gray(regs,width,write,read):
    for flow,(clk,kind,rst) in (("r",write),("w",read)):
        for i in range(width):
            previous=f"{flow}g[{i}]"
            for stage in (1,2):
                name=f"{flow}s{stage}[{i}]"
                expect(regs,name,"_"+kind,Q=name,CLK=clk,D=previous,**{kind:rst})
                previous=name


def certs(data,queue):
    # Z sign, four 12-bit bounding coordinates, two 12-bit nearest-point
    # coordinates and three unused Q6 bits vanish after constant folding.
    zero={63,253,254,255}|{i+j for i in (140,156,172,188,220,236) for j in range(4)}
    hdr=netlist(data,"osc9_header_v12")
    wires_in=regs(hdr)
    regs_out=regs(queue)
    dynamic=set(range(512))-zero
    check(set(map(int,re.findall(r"\bcertificate\[(\d+)\]",hdr)))==dynamic,"header consumers")
    for bus in ("terminal","cert1","cert2"):
        keys={int(k[len(bus)+1:-1]) for k in regs_out if k.startswith(bus+"[")}
        check(keys==dynamic,"mailbox lane presence "+bus)
    for i in sorted(dynamic):
        t,a,b=f"terminal[{i}]",f"cert1[{i}]",f"cert2[{i}]"
        expect(regs_out,t,"_E",Q=t,D=f"certificate[{i}]",CLK="nt_clk",CE="commit")
        expect(regs_out,a,"",Q=a,D=t,CLK="tx")
        expect(regs_out,b,"",Q=b,D=a,CLK="tx")
        expect(wires_in,f"captured[{i}]","",Q=f"captured_alias[{i}]",CLK="clk",D=f"certificate[{i}]")
    for body,port,wire in ((queue,"cert","cert2"),(netlist(data,"osr2_mac_v19"),"certificate","cert")):
        capture,=re.findall(r"\."+port+r" +\(\{([^}]*)\}\)",body)
        check(list(reversed(capture.split(", ")))==[
            "1'bx" if i in zero else f"{wire}[{i}]" for i in range(512)],"certificate order")
    bits=int(re.search(rb"CONSTANTS=512'h([0-9a-f]+);",raw(SV))[1],16)
    check(bits==sum(1<<i for i in zero),"header test mask")
    return dict(dynamic=len(dynamic),folded=sorted(zero),synchronous_capture=2*len(dynamic))


def structure(data):
    path=netlist(data,"contest_path_v9")
    top=netlist(data,"contest_board_v9")
    for i,cam in enumerate(("cam_a","cam_b"),1):
        name,=re.findall(r"^ +(camera_lines_v9\w*) +"+cam+r" +\(",path,re.M)
        gray(regs(netlist(data,name)),5,(f"nt_cam{i}_pclk","C","reset"),("nt_clk","R","rst"))
    queue=netlist(data,"contest_queue_v10")
    stream=regs(queue)
    gray(stream,6,("nt_clk","R","rst"),("tx","R","trst"))
    chain(stream,"cable","nt_led[7]","tx","trst")
    view=regs(netlist(data,"contest_view_v11"))
    chain(view,"a_sync","ack","nt_clk","rst")
    chain(view,"p_sync","pub","pix","prst")
    chain(view,"bar","bars","pix","prst")
    pair=regs(netlist(data,"pair_timestamp_v6"))
    for i in (1,2):
        chain(pair,"hs"+str(i),f"nt_cam{i}_href","nt_clk","rst_sync[2]")
        chain(pair,f"s{i}_sync",f"cam{i}_vs_tog_async","nt_clk","rst_sync[2]")
    board=regs(top)
    for bus,from_pin in (("vis","live"),("ovl","overflow[0]"),("ovr","overflow[1]")):
        chain(board,bus,from_pin,"nt_clk","rst_sync[2]")
    rst=board["rst_sync[0]"][1]["P"]
    chain(board,"rst_sync","1'b0","nt_clk",rst,"P")
    for key,(kind,pins) in board.items():
        if key.startswith("rst_sync_copy"):
            check(kind=="_P" and pins["P"]==rst and pins["D"]=="rst_sync[1]" and
                  pins["CLK"]=="nt_clk","reset distribution")
    for instance,out,pre,clk in (("rp","prst",rst,"pix"),("rt","trst",rst,"tx"),
                                 ("rc1","cr1","rst","nt_cam1_pclk"),("rc2","cr2","rst","nt_cam2_pclk")):
        parent=path if instance.startswith("rc") else top
        module,ports=re.search(r"^ +(reset_v8\w*) +"+instance+r" +\(([^;]+)\);",parent,re.M).groups()
        pin=clk if clk.startswith("nt_cam") else "clk"
        check(wires(ports)=={"rst":out,"arst":pre,pin:clk},"reset source "+out)
        reset=regs(netlist(data,module))
        chain(reset,"s","1'b0",pin,"arst","P")
        expect(reset,"s[3]","_P",Q="rst",D="s[2]",CLK=pin,P="arst")
    chain(regs(netlist(data,"latency_uart_v9")),"sync","nt_uart_rx","nt_clk","rst","S")
    chain(regs(netlist(data,"hdmi_guard_tx")),"q","quiet","tx","trst")
    mgmt=regs(netlist(data,"hdmi_guard_v15"))
    for bus,signal,last in (("st","snap","st[2]"),("qt","muted","report[48]"),
                            ("pt","applied","report[51]")):
        chain(mgmt,bus,signal,"nt_clk","rst",destination=last)
    modes=regs(netlist(data,"hdmi_guard_pixels"))
    for i in range(3):
        prev=f"choose[{i}]"
        for j in (1,2):
            dst=f"s{j}[{i}]"
            expect(modes,dst,"_R",Q=dst,D=prev,CLK="pix",R="prst")
            prev=dst
    ios=[wires(m.group()) for m in re.finditer(r"GTP_IOBUF\b[^;]+;",top)]
    od={p["IO"]:p["T"] for p in ios if p.get("I")=="1'b0"}
    check(len(ios)==7 and set(od)=={"hd_scl","hd_sda","i2c_scl[1]","i2c_scl[2]",
                                   "i2c_sda[1]","i2c_sda[2]"} and len(set(od.values()))==6 and
          all(n.startswith("\\") for n in od.values()),"open drain output cell")
    return dict(gray_dvp=40,gray_tx=24,mailbox=certs(data,queue),od_tristates=6,
                release_stages=dict(system=3,dvp1=4,dvp2=4,pixel=4,mac=4),
                physical_skew_ps=None,mtbf_hours=None)


def warnings(log):
    rows=log.decode("utf8",errors="replace").splitlines()
    labels=Counter(i.split(":")[1].strip() for i in rows if i.startswith(("W:","C:")))
    ignored=sum("Sdm-2008" in i and "ASYNC_REG" in i for i in rows)
    def edges(code):
        return sorted({i.split("'")[1] for i in rows if i.startswith("W: "+code+": Port '")})
    ins,outs=edges("Timing-4086"),edges("Timing-4087")
    check(len(ins)==28 and len(outs)==54,"unexpected external constraint set")
    check(ignored==25 and labels["Sdm-3005"]==2,"source warnings changed")
    return dict(ignored_async_attributes=ignored,inputs=ins,outputs=outs,
                messages={k:labels[k] for k in CLASSES},all_vendor_warnings_cleared=False)


def mask_cone(path):
    # Evaluate each mapped cell over a set of possible input values.
    # X inputs range independently over both voltages. A known output
    # therefore holds for every real completion, including shared fanout.
    blocks={}
    for m in re.finditer(r"\b(GTP_\w+) +[^;]+;",path):
        if m[1].startswith("GTP_DFF"):
            continue
        for pin,name in re.findall(r"\.(Z5?|COUT|O) +\(([^)]+)\)",m[0]):
            blocks[name.strip()]=(m.start(),m.end(),pin)
    ffs=regs(path)
    q={p["Q"]:(kind,p) for kind,p in ffs.values()}
    for output,data in (("b3b_intr","curve_intr"),("b3b_has_v","b3_has_v_w")):
        expect(ffs,output+"_vname","_RE",Q=output,CLK="nt_clk",CE="b3_v",
               D=data,R=r"\engine/vision/N375")
    net={}
    leaves={}
    used=set()
    active=set()
    def walk(name):
        if name in net or name in leaves or name in ("","1'b0","1'b1"):
            return
        if name in q:
            kind,p=q[name]
            src=p["D"]
            typ,idx=re.fullmatch(r"b2m_(mask|lwta_res|s5)\[(\d+)\]",src).groups()
            bit=int(idx)
            is_mask=typ=="mask"
            control="S" if is_mask else "R"
            check(kind=="_"+control+"E" and p["CE"]=="b2m_v" and p["CLK"]=="nt_clk" and
                  p[control]==r"\engine/vision/N375","B3 boundary "+name)
            if is_mask: check(name==f"b3_mask[{bit}]","wrong mask lane")
            if typ=="lwta_res":
                check(bit<8 and re.fullmatch(r"b3_best_d(?:\["+idx+r"\]|_"+idx+r"_\w*)",name),
                      "wrong winner replica")
            leaves[name]=(typ,bit)
            return
        check(name not in active,"combinational loop in selected WTA logic")
        active.add(name)
        i,j,pin=blocks[name]
        body=path[i:j]
        t=body.split()[0]
        ports=wires(body)
        used.add(i)
        if t in ("GTP_MUX2LUT7","GTP_MUX2LUT8"):
            # LUT bit index ordering I0 + 2*I1 + 4*S.
            table=0xca
            drivers=[ports["I0"],ports["I1"],ports["S"]]
        else:
            m=re.fullmatch(r"GTP_LUT([1-6])D?",t)
            check(m and pin in ("Z","Z5") and (pin=="Z" or t=="GTP_LUT6D"),"LUT type "+t)
            bits=5 if pin=="Z5" else int(m[1])
            num,base,val=re.search(r"\.INIT\((\d+)'([hb])([0-9a-fA-F]+)\)",body).groups()
            check(int(num)==1<<int(m[1]),"cell init size")
            table=int(val,16 if base=="h" else 2)&((1<<(1<<bits))-1)
            drivers=[ports[f"I{k}"] for k in range(bits)]
        # LUT6D shares physical pins. Resolve constants and ignore only
        # inputs that leave this output unchanged for every remaining
        # address. The paired output may use those same pins.
        for bit in reversed(range(len(drivers))):
            lower=upper=0
            for case in range(1<<(len(drivers)-1)):
                index=case+((case>>bit)<<bit)
                lower|=((table>>index)&1)<<case
                upper|=((table>>(index+(1<<bit)))&1)<<case
            if lower==upper or drivers[bit] in ("1'b0","1'b1"):
                table=upper if drivers[bit]=="1'b1" else lower
                del drivers[bit]
        for n in drivers:
            walk(n)
        active.remove(name)
        net[name]=(tuple(drivers),table)
    for name in ("b3_has_v_w","curve_intr"):
        walk(name)
    for typ,width in (("mask",96),("lwta_res",8)):
        check({i for t,i in leaves.values() if t==typ}==set(range(width)),"incomplete winner cone")
    @lru_cache(maxsize=None)
    def allowed(table,values):
        possible={0}
        for bit,v in enumerate(values):
            other={x+(1<<bit) for x in possible}
            if v is None: possible.update(other)
            elif v: possible=other
        values={(table>>x)&1 for x in possible}
        return values.pop() if len(values)==1 else None
    checked=0
    for d in range(256):
        middle=0<d<95
        for pattern in range(4 if middle else 1):
            mask={d-1:pattern&1,d+1:pattern>>1} if middle else {}
            state={"1'b1":1,"1'b0":0,"":None}
            for k,(kind,bit) in leaves.items():
                state[k]=((d>>bit)&1 if kind=="lwta_res" else
                          mask.get(bit) if kind=="mask" else None)
            for k,(inputs,table) in net.items():
                state[k]=allowed(table,tuple(state[i] for i in inputs))
            check(state["b3_has_v_w"]==(d<96) and state["curve_intr"]==(middle and pattern==3),
                  f"D96 mapped neighbor mismatch d={d} bits={pattern}")
            checked+=1
    check(checked==538,"winner cases")
    return dict(cells=len(used),test_cubes=checked,winners=256,masks=96,
                unselected_masks_free=True,aggregated_costs_free=True)


def negative_controls(path):
    # Two in-memory counterexamples. Never write or recompile the netlist.
    detected={}
    for pin in ("b3_has_v_w","curve_intr"):
        original,=(m for m in re.finditer(r"\bGTP_LUT\w* +[^;]+;",path)
                   if re.search(r"\.Z5? +\("+pin+r"\)",m[0]))
        fault=re.sub(r"\.INIT\((\d+)'[hb][0-9a-fA-F]+\)",r".INIT(\1'h0)",original[0])
        check(original[0]!=fault,"unchanged fault insertion")
        try:
            mask_cone(path[:original.start()]+fault+path[original.end():])
        except ValueError as error:
            check(str(error).startswith(("D96 mapped neighbor mismatch","incomplete winner cone")),
                  "unrelated fault rejection")
            detected[pin]=str(error)
        else:
            raise AssertionError("missed forced-zero "+pin)
    return detected


def main(name,simulate_now,seal,logic_only=False):
    if name.startswith("osr2_guard42_"):
        import stage_osr2_guard as stage
        from board19_osr2_guard_pins import home
    else:
        import stage_osr2 as stage
        from board19_osr2_pins import home
    project=stage.run_path(name)
    stage.verify(project)
    if logic_only:
        f=project/VM
        check(f.resolve(strict=True)==f,"indirect netlist")
        with f.open("rb") as fp, mmap.mmap(fp.fileno(),0,access=mmap.ACCESS_READ) as net:
            path=netlist(net,"sgm_5path_wta_fused")
            print(json.dumps(dict(run=name,structure=structure(net),wta=mask_cone(path),
                                  negative=negative_controls(path),bound_to_route=False)))
        return
    out=OUT/("board19_osr2_post_"+name[5:])
    check(out.resolve()==out,"indirect post-synthesis output")
    pds=Path(os.getenv("PG200_PDS","D:/PDS_2025.2/PDS_2025.2-ads/bin"))
    library=(pds.parent/"arch/vendor/pango/verilog/simulation").resolve(strict=True)
    oss=Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite")).resolve(strict=True)
    net=raw(project/VM)
    files=feedback(project,net)
    metadata=dict(name=name,script=sha(raw(Path(__file__))),source=sha(raw(project/"assembly.json")),
                  netlist=sha(net),models={k:sha(raw(library/k)) for k in LIB},
                  tools={k:sha(raw(oss/"bin"/k)) for k in ("iverilog.exe","vvp.exe")},
                  structure=structure(net),mapped_wta=mask_cone(netlist(net,"sgm_5path_wta_fused")))
    del net
    if simulate_now:
        out.mkdir()
        simulate(out,files,oss,library)
    metadata["simulation"]=compare(out,files)
    record=json.dumps(metadata,sort_keys=True,indent=2).encode()
    if simulate_now:
        create(out/"mapped.json",record)
    check(raw(out/"mapped.json")==record,"changed mapped simulation provenance")
    if simulate_now and not seal:
        print(json.dumps(dict(mapped=sha(record),simulation=metadata["simulation"]["stats"],
                              bound_to_route=False)))
        return
    # Bind only when PDS has stopped, using the complete pre-existing
    # qualification. Never replace it, never authorize a hardware download.
    receipt=raw(home(project)/"qualification.json")
    signed=json.loads(receipt)
    build=raw(project/"build.log")
    check(signed["run"]==name and signed["source"]==metadata["source"] and
          signed["sta"]["internal_pass"] and signed["external_pass"] is None and
          signed["sta"]["hashes"][VM]==metadata["netlist"] and
          signed["sta"]["hashes"]["build.log"]==sha(build) and
          Path(signed["bit"])==project/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit" and
          sha(raw(Path(signed["bit"])))==signed["sha"],"stale post-route receipt")
    note=dict(mapped=sha(record),qualification=sha(receipt),bit_sha=signed["sha"],
              warnings=warnings(build),external_pass=None,full_chip_equivalence=False,
              timing_simulation=False,programmed=False)
    report=json.dumps(note,sort_keys=True,indent=2).encode()
    if seal:
        create(out/"post.json",report)
    check(raw(out/"post.json")==report,"post-route review receipt mismatch")
    print(json.dumps(dict(post=sha(report),mapped=sha(record),simulation=metadata["simulation"]["stats"],
                          bound_to_route=True,external_pass=None)))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate",action="store_true",help="One new isolated post-synthesis test")
    p.add_argument("--seal",action="store_true",help="Attach once to an already qualified route")
    p.add_argument("--logic",action="store_true",help="Read-only mapped WTA and CDC checks")
    a=p.parse_args()
    if a.logic and (a.simulate or a.seal):
        p.error("--logic is independent of --simulate and --seal")
    main(a.run,a.simulate,a.seal,a.logic)
