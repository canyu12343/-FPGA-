"""Cross-check 34 generated E99 frames at the HDMI public outputs.

Input is anchored to the signed Swift pin tests and the freshly regenerated
Guard display. Only complete frames provide images. Ingress blank cycles are
repacked contiguous before each recorded commitment. Preserves the original
commit times, not every internal bubble. No serial port or socket is opened.
"""
import argparse
import os
from pathlib import Path
import sys
import subprocess
import json
import tempfile
import hashlib
import numpy as np

import guard_panel as panel
import swift_audit as rtl
from dev_pixels import stamp,require,sha,store
from test_panel_transport import prepared

sys.path.insert(0,str(panel.ART))
from panel_test import OUT,DUT,signature,vector
from panel_preview import overlay,save_raster

CPP=Path(__file__).with_suffix(".cpp")
PERIOD=450000
SIZE=1280*720
H=480
W=640


def reduce_pixels(f):
    q=f["disp_q"].astype(np.int32)
    conf=f["conf"]
    def cells(data):
        return data.reshape(240,2,320,2).transpose(0,2,1,3).reshape(240,320,4)
    valid=(q>0)&(q<6144)&((conf&82)==66)
    codes=np.sort(cells(np.where(valid,q,8191)),axis=2)
    lo,mid,upper,hi=np.moveaxis(codes,2,0)
    keep=(upper<8191)&(upper-mid<=64)&((mid-lo<=64)|((hi<8191)&(hi-upper<=64)))
    level=np.where(mid<1024,mid//64,np.where(mid<3072,12+mid//256,18+mid//512))
    light=(cells(f["left"]).sum(2,dtype="i4")*15+512)//1024
    return (np.where(keep,(level+1)*16,0)+light).astype("<u4")


def render(f):
    c=f["certificate"]
    box=[c[k] for k in ("x0","y0","x1","y1")]
    xyz=[c[k] for k in ("x_mm","y_mm","z_mm")]
    use=c["loc_ok"] and not c["loc_error"] and c["found"]
    if max(abs(x) for x in xyz)>9999 or xyz[-1]<=0:use=False
    zones=(3,)*5 if c["global_alert"]==3 else c["sectors"]
    packed=reduce_pixels(f)
    result=overlay(packed,box,xyz if use else None,None,True,zones)
    # Limit the reference corner length to the actual bounding box. The
    # public RTL never paints a corner outside of the submitted observation.
    if use and (box[2]-box[0]+1<16 or box[3]-box[1]+1<16):
        result=overlay(packed,box,xyz,None,True,zones)
        l,t,r,b=box
        left=result[120:600,:640]
        y,x=np.ogrid[:480,:640]
        inside=(x>=l)&(x<=r)&(y>=t)&(y<=b)
        mark=inside&((((x-l<2)|(r-x<2))&((y-t<16)|(b-y<16)))|
                     (((y-t<2)|(b-y<2))&((x-l<16)|(r-x<16))))
        left[:]=np.where(mark,0x4ae1c0,np.repeat(np.repeat(packed&15,2,axis=0),2,axis=1)*0x111111)
    return result.astype("<u4"),bool(use)


def pack_trial(target,geom,parent,row):
    index=row["index"]
    src=rtl.sync.home(parent) if index==rtl.sync.CASE else rtl.target(parent)/str(index)
    trace=src/"trace.txt"
    require(sha(trace)==row["trace"],"trace changed")
    events=[t.split() for t in trace.read_text("ascii").splitlines() if t.startswith("FRAME ")]
    require([int(x[1]) for x in events]==row["accepted"],"commit sequence")
    times=[int(x[2]) for x in events]
    offset=(times[0]//PERIOD-1)*PERIOD
    relative=[t-offset for t in times]
    # Ensure every commit is well clear of the three synchronizer stages.
    require(all(128<t%PERIOD<PERIOD-128 for t in relative),"ambiguous scan boundary")
    scans=relative[-1]//PERIOD+3
    require(scans<60,"first rate window must be empty")
    refs=[sum(t<PERIOD*i for t in relative) for i in range(scans)]
    label=target/("row"+str(index))
    n=len(times)
    plan=[f"{n} {scans}"]+[f"{t} {tag}" for t,tag in zip(relative,row["accepted"],strict=True)]
    label.with_suffix(".txt").write_text("\n".join(plan+[" ".join(map(str,refs))])+"\n",encoding="ascii")
    source=prepared(parent,row)
    rx=rtl.xyz.TrialDecoder(geom.wire)
    items=[]
    with label.with_suffix(".bin").open("xb") as feeds,label.with_suffix(".rgb").open("xb") as expected:
        overlay(np.zeros((240,320),"u4"),None,None,None,False).astype("<u4").tofile(expected)
        for msg in source:
            buf=msg["payload"].tobytes()
            frame=rx.push(buf,rtl.wire.SOURCE,float(msg["seconds"]))
            if frame is None:continue
            geom.check(frame)
            c=frame["certificate"]
            box=[c[k] for k in ("x0","y0","x1","y1")]
            point=[c[k] for k in ("x_mm","y_mm","z_mm")]
            # Verify the exact status+XYXY+XYZ 176 input bits against the
            # tail certificate itself, without substituting fitted coordinates.
            command=int(vector(box,point,c["status"]),16)
            require(command.to_bytes(22,"big")==buf[70:92],"wire certificate")
            feeds.write(command.to_bytes(24,"little"))
            packed=frame["left"].astype("<u4")+(frame["disp_q"].astype("<u4")<<8)+(frame["conf"].astype("<u4")<<24)
            packed.tofile(feeds)
            rgb,has=render(frame)
            rgb.tofile(expected)
            items.append(dict(frame=frame["frame_id"],checksum=frame["crc32"],corner=has,
                              zones=c["sectors"],xyz=point if has else None,
                              expected=hashlib.sha256(rgb.tobytes()).hexdigest()))
    require([x["frame"] for x in items]==row["accepted"] and rx.counts==row["counts"],"replay accounting")
    return dict(index=index,frames=items,scans=scans,commits=relative,source=row["frames"])


def execute(name,cmd,folder,env,dest):
    log=dest/(name+".log")
    with log.open("xb") as output:
        result=subprocess.run(cmd,cwd=folder,env=env,stdout=output,stderr=subprocess.STDOUT,timeout=1200)
    if result.returncode or name=="scan":print(log.read_text("utf-8",errors="replace")[-1050:],flush=True)
    require(result.returncode==0,name)


def test(run):
    require(run.startswith("guard42_"),"supported 42 Hz project required")
    ip,mac=rtl.address()
    record,geom,_=panel.verify(run,ip,mac)
    require(panel.LAYOUT in record,"Chinese panel missing")
    parent=record["display_parent"]
    trial=rtl.certified(parent,ip,mac)
    require(not trial["physical"] and len(trial["tests"])==8,"only simulated stream")
    src=panel.project(run)/"src"
    root=OUT/("wire_scan_"+stamp())
    require(root.resolve()==root,"local results only")
    root.mkdir()
    print(root.name,flush=True)
    source=signature(src)
    hashes={p.name:sha(p) for p in [CPP,Path(__file__),Path(__file__).with_name("test_panel_transport.py")]}
    oss=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    gcc=Path(os.environ.get("PG200_MINGW","D:/computer/mingw64/bin"))
    inc=oss/"share/verilator/include"
    env=dict(os.environ,PATH=os.pathsep.join([str(gcc),str(oss/"bin"),os.environ["PATH"]]),
             VERILATOR_ROOT=str(inc.parent))
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        folder=Path(tmp)
        obj=folder/"obj"
        obj.mkdir()
        scenes=[pack_trial(folder,geom,parent,r) for r in trial["tests"]]
        print("Accepted",[len(s["frames"]) for s in scenes],"candidates",
              [sum(f["corner"] for f in s["frames"]) for s in scenes],flush=True)
        execute("verilate",[oss/"bin/verilator_bin.exe","--cc","--Mdir",obj,"--top-module","contest_view_v11",
                "-Wno-WIDTH","-Wno-UNUSED","-Wno-DECLFILENAME","-Wno-CASEINCOMPLETE",*(src/name for name in DUT)],
                folder,env,root)
        execute("compile",[gcc/"g++.exe","-Wno-attributes","-O1","-std=c++17","-I"+str(obj),"-I"+str(inc),
                "-I"+str(inc/"vltstd"),CPP,inc/"verilated.cpp",inc/"verilated_threads.cpp",*sorted(obj.glob("*.cpp")),
                "-lpsapi","-o","test.exe"],folder,env,root)
        execute("scan",[folder/"test.exe"],folder,env,root)
        for scene in scenes:
            i=scene["index"]
            actual=np.fromfile(folder/f"row{i}.out",dtype="<u4").reshape(-1,720,1280)
            for item,rgb in zip(scene["frames"],actual,strict=True):
                actual_sha=hashlib.sha256(rgb.tobytes()).hexdigest()
                require(actual_sha==item["expected"],"full image error")
                file=root/f"sim_{i}_{item['frame']}.png"
                save_raster(file,rgb)
                item.update(rgb=actual_sha,png=sha(file))
    require(signature(src)==source and all(sha(CPP.parent/f)==v for f,v in hashes.items()),"sources changed")
    n=sum(s["scans"] for s in scenes)
    summary=dict(run=run,synthetic=True,physical=False,contiguous_repack=True,
                 source=source,scripts=hashes,scenes=scenes,scans=n,visible=n*SIZE,cycles=n*1650*750,
                 commits=sum(len(s["frames"]) for s in scenes))
    store(root/"summary.json",summary)
    print("PASS",root.name,summary["commits"],"images",n,"scans",summary["visible"],"visible pixels")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    test(p.parse_args().run)
