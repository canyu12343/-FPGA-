"""Feed actual development images through the existing Verilated camera-to-Ethernet top.

No board or network is opened. The identity profile retains calibration ID zero
and cannot publish metric data. The analysis of the decoded bytes is a separate
offline development step. Neither program alters the sealed original simulation.
"""
from pathlib import Path
from datetime import datetime
from test_contest_receiver import protocol,packets,PEER,ROOT,np
from quality_bank import observations,raster,metadata,sources,sha,save,OUT
import json,subprocess,argparse,sys,re
HERE=Path(__file__).resolve()
SIM=ROOT/".sim_out/v9"
ORIGINAL=SIM/"live_sim_20261220_175212_115"/"identity"
RUNNER="bd9cf73352f50ff8f53c4303432087c16d9c4a099839c5c3ecf9c4789c12c57a"
GRID="6ffef3202fc9109983f351ff9e2194b74fc9f5d1f370cdab503253c006de5124"
VIEWS={"near_vga":[0,10,11],"carton":[0,1,2],"white":[0,1,2],"far_vga":[0,2,3]}


def inputs():
    roster={}
    for item,m in observations():
        g=item["group"]
        if item["index"] in VIEWS.get(g,[]):roster[g,item["index"]]=item
    if len(roster)!=12:raise ValueError("development inputs")
    return roster


def hashes():
    files=[HERE,HERE.with_name("test_contest_receiver.py"),ORIGINAL/"grid_boot.hex",ORIGINAL/"run.exe",
           ORIGINAL/"main.cpp",ORIGINAL/"tb_contest_stream_v9.sv",ORIGINAL/"depth_profile.vh",
           OUT/(ORIGINAL.parent.name+".json"),OUT/("raw_verify_"+ORIGINAL.parent.name+".json")]
    receipts={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    if sha(ORIGINAL/"run.exe")!=RUNNER or sha(ORIGINAL/"grid_boot.hex")!=GRID:
        raise ValueError("not the sealed Windows identity simulator")
    return {**sources(),**receipts}


def generate(roster,group):
    stream=bytearray()
    for i in VIEWS[group]:
        item=roster[group,i]
        for im in raster(item)[:2]:
            if im.shape!=(480,640) or im.dtype!="u1":raise ValueError("VGA luma")
            stream.extend(im.tobytes())
    return bytes(stream)


def check(ok,why):
    if not ok:raise ValueError(why)


def decode(p,roster,group):
    if not __debug__:raise RuntimeError("Ethernet/IP checks require assertions")
    stream=(p/"input.bin").read_bytes()
    check(stream==generate(roster,group),"unexpected scene order")
    check(sha(p/"grid_boot.hex")==GRID,"wrong identity table")
    log=(p/"run.log").read_text(encoding="utf8",errors="replace")
    check((p/"exit.txt").read_text().strip()=="0" and "PASS integrated OSC9:" in log and "FAIL" not in log,
          "RTL monitor failure")
    check("mode=0 accepted=3 killed=0" in log and "last_display=3 wire=7171200" in log,"not all images published")
    wire=(p/"frames.wire").read_bytes()
    check(len(wire)==1494*4800,"wire length")
    dec=protocol.Decoder()
    result=[]
    for j,packet in enumerate(packets(wire)):
        f=dec.push(packet,PEER,.004+j*.030/1600)
        if f is None:continue
        k=len(result)
        check(f["frame_id"]==k+1 and not f["calib_id"] and not f["certificate"]["found"],"identity guard")
        check(f["raw"]==(p/f"core_{k+1}.raw").read_bytes(),"wire vs core")
        src=np.frombuffer(stream,dtype="u1").reshape(3,2,480,640)[k].astype("i")
        y=((src&248)+(src>>5)+(src&252)+(src>>6))//2
        for e,name in enumerate(("left","right")):
            check(np.array_equal(f["raw_"+name],y[e]),"RGB565")
            y[e,-1,:]=0;y[e,:,-1]=0
            check(np.array_equal(f[name],y[e]),"identity and boundary")
        result.append(f)
    check(dec.counts=={"complete":3} and len(result)==3,"incomplete receive")
    return result


def group_info(p,roster,group):
    frames=decode(p,roster,group)
    raw={f.name:sha(f) for f in sorted(p.iterdir()) if f.is_file()}
    if set(raw)!={"grid_boot.hex","input.bin","run.log","exit.txt","frames.wire","core_1.raw","core_2.raw","core_3.raw"}:
        raise ValueError("unaccounted artifact")
    rows=[]
    for i,f in zip(VIEWS[group],frames,strict=True):
        conf=f["conf"];q=f["disp_q"]
        a=f["certificate"]
        rows.append(dict(index=i,original=roster[group,i]["sha256"],id=f["frame_id"],crc=f["crc32"],
                         alert_ms=a["alert_ms"],committed_ms=a["commit_ms"],invalid=a["invalid"],excluded=a["excluded"],
                         reliable=int(np.count_nonzero(protocol.reliable(q,conf))),cal_id=f["calib_id"]))
    return dict(raw=raw,packets=4800,frames=rows)


def record(folder,execute=False):
    if not re.fullmatch(r"objects_\d{8}_\d{6}_\d{6}",folder.name) or folder.resolve().parent!=SIM:
        raise ValueError("select a dedicated verification directory")
    start=hashes()
    roster=inputs()
    result={}
    for group in VIEWS:
        p=folder/group
        if execute:
            p.mkdir()
            (p/"grid_boot.hex").write_bytes((ORIGINAL/"grid_boot.hex").read_bytes())
            (p/"input.bin").write_bytes(generate(roster,group))
            print(datetime.now(),"start",group,flush=True)
            with (p/"run.log").open("xb") as log:
                child=subprocess.run([str(ORIGINAL/"run.exe"),"3","310","0","0",str(p/"input.bin")],
                    cwd=p,stdout=log,stderr=subprocess.STDOUT,timeout=1200)
            (p/"exit.txt").write_text(str(child.returncode)+"\n",encoding="ascii")
        result[group]=group_info(p,roster,group)
        print(datetime.now(),"verified",group,flush=True)
    if hashes()!=start:raise ValueError("source changed")
    return dict(run=folder.name,train_only=True,physical=False,calibrated=False,real_accuracy=False,verilator=True,
                sources=start,pins=metadata(),groups=result,total_packets=19200,total_frames=12)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--check")
    args=parser.parse_args()
    if args.check:
        output=Path(args.check)
        r=json.loads(output.read_bytes())
        if r!=record(SIM/r["run"]):raise ValueError("evidence mismatch")
    else:
        folder=SIM/("objects_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        output=OUT/(folder.name+".json")
        print(folder,flush=True)
        r=record(folder,True)
        save(output,r)
    print("PASS actual RTL pixels and all Ethernet bytes",output,sha(output))
