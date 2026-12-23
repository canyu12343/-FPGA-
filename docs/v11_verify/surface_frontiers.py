"""Drive the two unchanged E99 localization branches on synthetic matching-core Q6.

This is an isolated functional experiment. The dense input is a sealed E98
Verilator result with the identical support bit. The locator sees bits 7,4,1.
The XYZ output is checked byte for byte, including unoccupied slots. Only the
scene proposal branch and metric packet arithmetic are replayed, not the network,
DVP capture or asynchronous timing. Use the procedural bench camera throughout.
"""
import argparse
import hashlib
import os
import re
import struct
import subprocess
from pathlib import Path
from dev_pixels import ROOT, WORK, RESULTS, require, get, sha, store, stamp, np, cv2
from geometry_v11.quality import cloud_profile as xyz
from handling_trial import resolve, trial_path, capacity, rig
import handling_rig_score as base
from room_verify import pixels
from metric_trial import CODE

META = struct.Struct("<36I")
ROW = META.size + xyz.SIZE
CAM = rig.CAM


def binary(folder):
    require(re.fullmatch(r"surface_\d{8}_\d{6}_\d{6}",folder),"assembly ID")
    d=WORK/folder
    require(d.resolve()==d,"unbound directory")
    lock=get(d/"lock.json")
    require(re.fullmatch(r"cloud_\d{8}_\d{6}_\d{6}_s[123]",lock["stage"]),"physical source")
    staged=ROOT/".sim_out/pds_v10"/lock["stage"]/"pin_trial/src"
    paths={staged/(f+".v") for f in ("scene_gate_v11","frontier_locator_v10",
        "frontier_ccl_v10","rank_v11","xyz8_v12","stereo_vision_top","contest_path_v9")}
    exe=d/"obj/surface.exe"
    expected=paths|{Path(__file__).with_name(n) for n in
                ("tb_surface_replay.sv","surface_replay.cpp","build_surface.ps1")}|{exe}
    files=lock["entries"]
    require(len(files)==len(expected) and {ROOT/e["file"] for e in files}==expected,"assembly")
    for item in files:
        p=ROOT/item["file"]
        require(p.resolve()==p and sha(p)==item["sha"].lower(),"binary input "+p.name)
    src=(staged/"scene_gate_v11.v").read_text(encoding="utf8")
    require(len(re.findall(r"\bin_conf\b",src))==3 and
        "(in_conf&8'h12)" in src and "in_conf[7]" in src, "locator flags changed")
    return exe


def snapshot(assembly,folder):
    exe=binary(assembly)
    return dict(build=sha(exe.parent.parent/"lock.json"),driver=sha(Path(__file__)),
        packed=sha(Path(xyz.__file__)),core=base.lock(folder.parent),
        manifest=sha(folder/"index.json"),io=sha(Path(__file__).with_name("room_verify.py")),
        camera=CAM)


def digest(payload):
    return hashlib.sha256(payload).hexdigest()


def decoded(words,shot):
    cycles,mask,components,foreground,rows,crc,j,magic=words[:8]
    require(magic==0x58393900 and j==shot and 307200<=cycles<397200 and
            mask in (0,1,3,7,15) and components<=foreground<=307200 and rows<=480,
            "RTL record header")
    found=[]
    for i in range(4):
        if not mask & (1<<i):
            continue
        start=8+7*i
        x0,y0,x1,y1=words[start:start+4]
        x,y,z=[v-(1<<32) if v>>31 else v for v in words[start+4:start+7]]
        require(0<=x0<=x1<640 and 0<=y0<=y1<480 and z>0,"malformed candidate")
        found.append(dict(x0=x0,y0=y0,x1=x1,y1=y1,x_mm=x,y_mm=y,z_mm=z))
    return dict(frame=shot,cycles=cycles,components=components,foreground=foreground,
                strips=rows,hash=crc,found=found)


def checked(frame,sha256):
    # Materialize the exact same wire image, after RTL equivalence is established.
    buf=xyz.reference(frame["disp_q"],frame["conf"],xyz.coefficients(CAM)).tobytes()
    require(digest(buf)==sha256,"wrong metric payload")
    return buf


def run(exe,frames):
    src=np.empty((8,480,640),CODE)
    for k in CODE.names:src[k]=frames[k]
    env=os.environ.copy()
    if os.name=="nt":env["PATH"]=env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    result=subprocess.run([str(exe)],env=env,input=src.tobytes(),timeout=390,
                    stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    require(result.returncode==0 and len(result.stdout)==ROW*8,
            f"surface RTL exit {result.returncode}: {result.stderr[:96]!r} bytes {len(result.stdout)}")
    out=[]
    for j,f in enumerate(frames):
        head=decoded(META.unpack_from(result.stdout,ROW*j),j)
        cloud=result.stdout[ROW*j+META.size:ROW*(j+1)]
        points=xyz.validate(cloud,f["disp_q"],f["conf"],xyz.coefficients(CAM))
        out.append(dict(head,points=points,payload=digest(cloud)))
    return out


def collect(assembly,folder,short=False):
    proof=snapshot(assembly,folder)
    rows=base.table(folder)
    exe=binary(assembly)
    pairs=list(rows.items())
    if short:pairs=pairs[:2]+pairs[-4:]
    records=[]
    for (i,k),row in pairs:
        capacity()
        raw=pixels(folder,i,k,row)
        samples=run(exe,raw)
        records.append(dict(index=i,exposure=k,input=row["codes"],samples=samples))
        if len(records)%8==0 or short:
            print(len(records),len(pairs),samples[-1]["points"],samples[-1]["cycles"],flush=True)
    require(proof==snapshot(assembly,folder),"new build")
    dest=RESULTS/("surface_rtl_"+stamp()+".json")
    seal=store(dest,dict(assembly=assembly,input=folder.name,source=proof,
        development=True,synthetic=True,physical=False,sample=short,rows=records))
    items=[s for r in records for s in r["samples"]]
    print("PASS",len(items),"frames",len(items)*xyz.SIZE,"wire bytes",
          sum(s["points"] for s in items),"valid",sum(bool(s["found"]) for s in items),"CCL")
    print(dest.name,seal,flush=True)


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("assembly")
    arg.add_argument("build")
    arg.add_argument("run")
    arg.add_argument("--short",action="store_true")
    a=arg.parse_args()
    cv2.setNumThreads(1)
    collect(a.assembly,resolve(trial_path(a.build),a.run),a.short)
