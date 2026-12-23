"""Exercise the complete V17 input and output buses with non-camera fixtures."""
from pathlib import Path
import argparse
import os
import json
import re
import hashlib
import tempfile
import numpy as np
import detail_panel as design
import detail_cells as ref
import panel_wire_scan as suite
from panel_test import signature,DUT,OUT,HERE,vector,make_scene
from panel_preview import overlay, save_raster
from dev_pixels import store,sha,require,stamp
import udp_contest_v9 as wire

TYPES={"stream":HERE/"panel_stream.cpp","pins":suite.CPP}
W=640
H=480
N=W*H
V=1280*720
PALETTE=ref.palette()


def version():
    files=[Path(__file__),Path(ref.__file__),Path(design.__file__),Path(suite.__file__),
           HERE/"panel_preview.py",*TYPES.values()]
    return {f.name:sha(f) for f in files}


def stamp_rgb(rgb,frame):
    packed=ref.cells(frame)
    active,_=ref.layers(packed)
    require(not np.any(active & ~ref.native(frame)),"filled missing pixel")
    indices=(packed>>8).repeat(2,0).repeat(2,1)
    rgb[120:600,640:]=PALETTE[np.where(active,indices,0)]
    return rgb.astype("<u4")


def stream(folder):
    # Use the unmodified V16 load/short-page/commit/stale stimulus. The
    # reference extracts its physical input values before quantising again.
    cell,box,pt=make_scene()
    cell.astype("<u2").tofile(folder/"sample.bin")
    frame=np.zeros((H,W),dtype=wire.DTYPE)
    code=cell.repeat(2,0).repeat(2,1).astype(np.int32)
    frame["left"]=(code&15)*17
    bins=code>>4
    frame["conf"]=np.where(bins>0,0x42,0)
    hi=np.r_[ref.OLD[1:],6144]
    frame["disp_q"]=np.r_[0,(hi+ref.OLD)//2][bins]
    require(np.array_equal(ref.reduce_pixels(frame),cell),"source stimulus")
    words=[int(vector(box,p,flags),16).to_bytes(24,"little")
           for p,flags in [(pt,0xd064),([-10000,0,1],0xdc00)]]
    (folder/"words.bin").write_bytes(b"".join(words))
    with (folder/"images.bin").open("xb") as f:
        overlay(cell,box,None,None,False,(3,)*5).astype("<u4").tofile(f)
        for hz in (None,42):
            for p,z in ((pt,(0,1,2,1,0)),(None,(3,)*5)):
                stamp_rgb(overlay(cell,box,p,hz,True,z),frame).tofile(f)


def frame_words(a):
    arr=np.empty((H,W),dtype=wire.DTYPE)
    arr["left"]=a&255
    arr["disp_q"]=(a>>8)&65535
    arr["conf"]=a>>24
    return arr


def pin_cases(folder,geom,parent,trial):
    expected=[]
    for row in trial["tests"]:
        # The original E99 decoder independently verifies CRC, optical ID,
        # proposal, XYZ8, sequence and user indicators before this step.
        scene=suite.pack_trial(folder,geom,parent,row)
        prefix=folder/("row"+str(row["index"]))
        old=np.fromfile(prefix.with_suffix(".rgb"),dtype="<u4").reshape(-1,720,1280)
        with prefix.with_suffix(".bin").open("rb") as f:
            for k,item in enumerate(scene["frames"]):
                require(len(f.read(24))==24,"command")
                raw=np.frombuffer(f.read(N*4),"<u4").reshape(H,W)
                rgb=old[k+1]
                require(hashlib.sha256(rgb.tobytes()).hexdigest()==item["expected"],"E99 frame")
                stamp_rgb(rgb,frame_words(raw))
            require(not f.read(1),"extra data")
        old.tofile(prefix.with_suffix(".rgb"))
        expected.append((len(scene["frames"]),scene["scans"]))
    require(len(expected)==8 and sum(n for n,t in expected)==34 and sum(t for n,t in expected)==79,
            "different E99 fixtures")
    return expected


def random_cases(folder):
    rng=np.random.default_rng(172342)
    expected=[]
    for i in range(8):
        prefix=folder/("row"+str(i))
        offset=332000+8521*i
        times=[offset+j*642857 for j in range(4)]
        scans=times[-1]//450000+3
        refs=[sum(t<450000*j for t in times) for j in range(scans)]
        header=[f"4 {scans}"]+[f"{t} {k+1}" for k,t in enumerate(times)]
        prefix.with_suffix(".txt").write_text("\n".join(header+[" ".join(map(str,refs))])+"\n","ascii")
        with prefix.with_suffix(".bin").open("xb") as data,prefix.with_suffix(".rgb").open("xb") as rgb:
            overlay(np.zeros((240,320),np.uint32),None,None,None,False).astype("<u4").tofile(rgb)
            for j in range(4):
                # Include all masks, diagonal holes, bin boundaries, split
                # pairs, overflow and the exact 31/32/33-code threshold.
                base=rng.integers(1,6144,(H//2,W//2,1),dtype=np.int32)
                signs=rng.choice([-65,-33,-32,-31,-1,0,0,1,31,32,33,65],size=(H//2,W//2,4))
                if j==1:base=rng.choice(np.r_[0,ref.LOW,6144],size=base.shape)
                if j==2:signs=np.broadcast_to(np.asarray([0,0,96,96]),signs.shape)
                if j==3:signs=np.zeros_like(signs)
                q=ref.image((base+signs)&65535).astype(np.uint32)
                pat=((np.arange(N//4,dtype=np.uint32).reshape(H//2,W//2,1)+i)%16)
                flags=ref.image((pat&ref.MASK)!=0)
                good=rng.choice([0x42,0x43,0xc2,0xc3],size=(H,W))
                bad=rng.choice([0x00,0xd2,0x80,0x40,0x02],size=(H,W))
                conf=np.where(flags,good,bad).astype(np.uint32)
                if j==2:conf.fill(0x42)
                luma=rng.integers(0,256,(H,W),dtype=np.uint32)
                encoded=(luma|(q<<8)|(conf<<24)).astype("<u4")
                frame=frame_words(encoded)
                box=[69,117,378,420];point=[-64,84,1705]
                data.write(int(vector(box,point,0xd064),16).to_bytes(24,"little"))
                encoded.tofile(data)
                img=overlay(ref.reduce_pixels(frame),box,point,None,True,(0,1,2,1,0))
                stamp_rgb(img,frame).tofile(rgb)
        expected.append((4,scans))
    return expected

def inspect_scan(lines,plan):
    required=[f"PASS wire {i} frames {n} scans {s} pixels {s*V}" for i,(n,s) in enumerate(plan)]
    require(lines.splitlines()==required,"raster result")
    return dict(published=sum(n for n,s in plan),scans=sum(s for n,s in plan),
                pixels=sum(s*V for n,s in plan))


def check_dwell(lines):
    expected=[f"PASS raster {i} active {(i+1)*V}" for i in range(76)]
    expected.append("PASS async full scan 42 FPS 94050000 cycles 70041600 pixels, fresh to stale")
    require(lines.splitlines()==expected,"wrong periodic scan")


def validate(d,report):
    require(report["run"]==d.name and report["assembly"]==sha(d/"assembly.json")
            and report["scripts"]==version() and report["units"]==signature(d/"src")
            and report["synthetic"] and not report["field"],"other sources")
    logs=report["logs"]
    require(set(logs)=={"verilate","build_pins","build_stream","stream","noise","wire"},"missing results")
    folder=d/"detail_test"
    require(folder.resolve()==folder,"redirected folder")
    for name,value in logs.items():
        path=folder/(name+".log")
        require(path.resolve()==path and sha(path)==value,"changed log")
    for kind,n,s in (("wire",34,79),("noise",32,64)):
        checks=inspect_scan((folder/(kind+".log")).read_text(),report[kind]["plan"])
        require(checks["scans"]==s and checks["published"]==n and
                checks==report[kind]["verified"],"evidence count")
    check_dwell((folder/"stream.log").read_text())
    return report


def run(name):
    d=design.base.project(name)
    design.verify(d)
    ip,mac=suite.rtl.address()
    rec,geom,_=design.base.verify(design.SOURCE,ip,mac)
    parent=rec["display_parent"]
    trial=suite.rtl.certified(parent,ip,mac)
    require(not trial["physical"],"digital inputs only")
    src=d/"src";dest=d/"detail_test"
    require(dest.resolve()==dest and not (d/design.RECEIPT).exists(),"new trial required")
    dest.mkdir()
    case=dict(run=name,assembly=sha(d/"assembly.json"),scripts=version(),units=signature(src),
              field=False,synthetic=True,packet_trial=sha(suite.rtl.target(parent)/"summary.json"))
    oss=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    gcc=Path(os.environ.get("PG200_MINGW","D:/computer/mingw64/bin"))
    inc=oss/"share/verilator/include"
    env=dict(os.environ,PATH=os.pathsep.join([str(gcc),str(oss/"bin"),os.environ["PATH"]]),
             VERILATOR_ROOT=str(inc.parent))
    with tempfile.TemporaryDirectory(dir=d) as tmp:
        directory=Path(tmp)
        obj=directory/"obj"
        obj.mkdir()
        def call(k,cmd,work=directory):
            print(k,flush=True)
            suite.execute(k,cmd,work,env,dest)
        call("verilate",[oss/"bin/verilator_bin.exe","--cc","--Mdir",obj,"--top-module","contest_view_v11",
             "-Wno-WIDTH","-Wno-UNUSED","-Wno-DECLFILENAME","-Wno-CASEINCOMPLETE",*(src/n for n in DUT)])
        for role,cpp in TYPES.items():
            call("build_"+role,[gcc/"g++.exe","-Wno-attributes","-O1","-std=c++17","-I"+str(obj),
                 "-I"+str(inc),"-I"+str(inc/"vltstd"),cpp,inc/"verilated.cpp",inc/"verilated_threads.cpp",
                 *sorted(obj.glob("*.cpp")),"-lpsapi","-o",role+".exe"])
        stream(directory)
        call("stream",[directory/"stream.exe","42"])
        check_dwell((dest/"stream.log").read_text())
        for typ in ("noise","wire"):
            sub=directory/typ
            sub.mkdir()
            plan=random_cases(sub) if typ=="noise" else pin_cases(sub,geom,parent,trial)
            call(typ,[directory/"pins.exe"],sub)
            seen=inspect_scan((dest/(typ+".log")).read_text(),plan)
            case[typ]=dict(plan=plan,verified=seen)
            if typ=="wire":
                images=np.fromfile(sub/"row0.out","<u4").reshape(-1,720,1280)
                for i,frame in enumerate(images):save_raster(dest/("generated_"+str(i)+".png"),frame)
            print("PASS",typ,seen,flush=True)
    case["logs"]={p.stem:sha(p) for p in dest.glob("*.log")}
    design.verify(d)
    validate(d,case)
    store(d/design.RECEIPT,case)
    print("PASS V17",name,sha(d/design.RECEIPT),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    run(parser.parse_args().run)
