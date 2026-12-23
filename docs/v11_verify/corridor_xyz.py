"""Replay the E99 CCL and XYZ blocks with the archived calibration, E97 dev pixels only.

The original development captures contain no CCL coordinates or XYZ8 payload.
Recreate the axial support bit and feed exactly the preserved Q6/confidence
into the simulated localization branches. Never replace an observed frame.
The temporary build contains constants and code, never camera images.
"""
import argparse
import os
import re
from pathlib import Path
import subprocess
from dev_pixels import ROOT,WORK,cv2,np,get,store,sha,require,stamp
from studio_archive import station
from geometry_v11 import support_profile as axes
import surface_frontiers as rtl
import floor_probe as registry
import development_bench as db


HERE=Path(__file__).parent.resolve()
TEMPLATE=HERE/"tb_surface_replay.sv"
ENGINE=HERE/"surface_replay.cpp"
SOURCES=("scene_gate_v11.v","frontier_locator_v10.v","frontier_ccl_v10.v","rank_v11.v","xyz8_v12.v")


def profile(assembly):
    reference=rtl.binary(assembly)
    stage=get(reference.parent.parent/"lock.json")["stage"]
    folder=ROOT/".sim_out/pds_v10"/stage/"pin_trial/src"
    profile=folder/"depth_profile.vh"
    path=folder/"contest_path_v9.v"
    mac=folder/"contest_mac_v9.v"
    bounds=profile.read_text(encoding="utf8")
    source=mac.read_text(encoding="utf8")
    cam=station()[1]
    files=[TEMPLATE,ENGINE,profile,mac,path,Path(rtl.__file__),Path(__file__),Path(axes.__file__),
           Path(rtl.xyz.__file__),*(folder/name for name in SOURCES)]
    require(all(x.resolve()==x for x in files),"redirected build input")
    sig={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    wrapper=TEMPLATE.read_text(encoding="utf8")
    for key,expected in zip(["FX_INT","FY_INT","CX_INT","CY_INT","FB_MM_Q4"],
             [round(cam[k]) for k in ("fx","fy","cx","cy")]+[round(cam["fx"]*cam["baseline_mm"]*64)]):
        match=re.findall(r"V9_"+key+r"\s*=\s*(\d+)\s*;",bounds)
        require(match==[str(expected)],"CCL coefficient "+key)
        wrapper,n=re.subn(r"\."+key+r"\(\d+\)","."+key+"("+str(expected)+")",wrapper)
        require(n==1,"template "+key)
    for key,num in zip(("STEP","ORIGIN_X","ORIGIN_Y","F_B"),rtl.xyz.coefficients(cam)):
        value=("22" if key=="STEP" else "32")+"'d"+str(num)
        require("."+key+"("+value+")" in source,"XYZ coefficient "+key)
        wrapper,n=re.subn(r"\."+key+r"\(\d+'d\d+\)","."+key+"("+value+")",wrapper)
        require(n==1,"XYZ template "+key)
    require(".cfg_ccl_d_min(16'd64),.cfg_ccl_d_max(16'd6080),.cfg_ccl_min_area(16'd16)"
               in path.read_text(encoding="utf8"),"CCL settings")
    return folder,dict(files=sig,parent=assembly,wrapper=rtl.digest(wrapper.encode("utf8"))),wrapper


def build(assembly):
    source,first,wrapper=profile(assembly)
    d=WORK/("desk_xyz_"+stamp())
    obj=d/"obj"
    require(d.resolve()==d and not d.exists(),"build path")
    obj.mkdir(parents=True)
    print(d.name,flush=True)
    top=d/TEMPLATE.name
    top.write_bytes(wrapper.encode("utf8"))
    exe=obj/"surface.exe"
    oss=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    gcc=Path(os.environ.get("PG200_MINGW","D:/computer/mingw64/bin"))
    inc=oss/"share/verilator/include"
    env=os.environ.copy()
    env["PATH"]=os.pathsep.join([str(gcc),str(oss/"bin"),env["PATH"]])
    env["VERILATOR_ROOT"]=str(inc.parent)
    def command(name,args):
        with (d/(name+".log")).open("xb") as out:
            code=subprocess.call([str(v) for v in args],env=env,cwd=source,
                creationflags=subprocess.CREATE_NO_WINDOW,stdout=out,stderr=subprocess.STDOUT,timeout=720)
        require(not code,"check "+name+".log")
    warn="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ LATCH PINMISSING"
    command("rtl",[oss/"bin/verilator_bin.exe","--cc","--Mdir",obj,"--top-module",TEMPLATE.stem,
            *["-Wno-"+v for v in warn.split()],*[source/n for n in SOURCES],top])
    command("model",[gcc/"g++.exe","-Wno-attributes","-O2","-march=native","-std=c++17",
            "-I"+str(obj),"-I"+str(inc),"-I"+str(inc/"vltstd"),ENGINE,inc/"verilated.cpp",
            inc/"verilated_threads.cpp",*sorted(obj.glob("*.cpp")),"-lpsapi","-o",exe])
    require(profile(assembly)[1]==first and sha(top)==first["wrapper"],"build changed")
    print("BUILT",store(d/"lock.json",dict(signature=first,binary=sha(exe))),flush=True)
    return d.name


def open_build(name):
    require(re.fullmatch(r"desk_xyz_\d{8}_\d{6}_\d{6}",name),"model key")
    d=WORK/name
    exe=d/"obj/surface.exe"
    check=d/"lock.json"
    require(exe.resolve()==exe and check.resolve()==check,"linked model")
    lock=get(check)
    require(sha(exe)==lock["binary"] and
        profile(lock["signature"]["parent"])[1]==lock["signature"] and
        sha(d/TEMPLATE.name)==lock["signature"]["wrapper"],"unknown executable")
    return exe,sha(check)


def materialize(f):
    # Preserve all matching and confidence bits except the E99 bit under test.
    row=np.empty(f.shape,rtl.CODE)
    row["disp_q"]=f["disp_q"]
    c=f["conf"]
    row["conf"]=(c&254)|axes.reference(f["disp_q"],c).astype(np.uint8)
    return row


def run(exe,frames,cam):
    src=np.stack([materialize(f) for f in frames])
    require(src.dtype==rtl.CODE and src.shape==(8,480,640),"packed words")
    env=os.environ.copy()
    env["PATH"]=env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    note=subprocess.run([str(exe)],env=env,input=src.tobytes(),timeout=390,
        creationflags=subprocess.CREATE_NO_WINDOW,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    require(note.returncode==0 and len(note.stdout)==rtl.ROW*8,
       "desk RTL failed "+str((note.returncode,len(note.stdout))))
    out=[]
    for j,row in enumerate(src):
        start=j*rtl.ROW
        header=rtl.decoded(rtl.META.unpack_from(note.stdout,start),j)
        cloud=note.stdout[start+rtl.META.size:start+rtl.ROW]
        n=rtl.xyz.validate(cloud,row["disp_q"],row["conf"],rtl.xyz.coefficients(cam))
        out.append(dict(header,points=n,payload=rtl.digest(cloud)))
    return out


def collect(name):
    exe,identity=open_build(name)
    before=db.versions([Path(__file__),Path(registry.__file__)])
    bank={}
    for key,frames,cam,_,old in registry.inputs():
        require(cam==station()[1] and len(frames)==8 and key not in bank,"inputs")
        rtl.capacity()
        values=run(exe,frames,cam)
        bank[key]=dict(samples=values,sensor_sha256=old["sensor_sha256"])
        if len(bank)%3==0:print(len(bank),flush=True)
    require(len(bank)==27 and identity==open_build(name)[1] and
       before==db.versions([Path(__file__),Path(registry.__file__)]),"incomplete")
    dest=db.path("desk_rtl_"+stamp()+".json")
    records=[s for a in bank.values() for s in a["samples"]]
    print(dest.name,store(dest,dict(software=before,model=name,assembly=identity,records=bank,
        simulated_wire=True,development_only=True,blind_opened=False)),flush=True)
    print("PASS",len(records),"exposures",sum(e["points"] for e in records),
          "valid",sum(bool(e["found"]) for e in records),"with CCL")


def verified(name,digest):
    require(re.fullmatch(r"desk_rtl_\d{8}_\d{6}_\d{6}\.json",name),"desk source")
    p=db.path(name)
    require(sha(p)==digest,"changed decisions")
    r=get(p)
    require(r["software"]==db.versions([Path(__file__),Path(registry.__file__)]) and
       r["assembly"]==open_build(r["model"])[1] and r["development_only"] and
       not r["blind_opened"] and r["simulated_wire"] and len(r["records"])==27,"desk scope")
    return r["records"]


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    opt=arg.add_mutually_exclusive_group(required=True)
    opt.add_argument("--build")
    opt.add_argument("--assembled")
    a=arg.parse_args()
    cv2.setNumThreads(1)
    collect(build(a.build) if a.build else a.assembled)
