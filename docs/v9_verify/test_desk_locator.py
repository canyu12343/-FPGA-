"""Replay raw RTL Q6/confidence and generated faults through the complete candidate.
No classifier, reference geometry or camera-truth dimensions are input to the HDL.
"""
import os
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):os.environ[k]="1"
from build_desk import (verify,execute,CASES,ROOT,SIM,OUT,Path,digest,read,save,check,datetime,
                        argparse,re)
from test_center_xyz import params,project
from object_wire import inputs,decode,VIEWS,record
from surface_bank import WIRE
from support_hw import np,cv2,fit,gates,filtered,objects,bounds
from hashlib import sha256
HERE=Path(__file__).resolve()


def wire():
    receipt=read(WIRE)
    path=SIM/receipt["run"]
    check(record(path)==receipt and receipt["train_only"] and not receipt["physical"],"prerequisite changed")
    roster=inputs()
    for g,ids in VIEWS.items():
        for i,f in zip(ids,decode(path/g,roster,g),strict=True):
            yield "wire_"+g+"_"+str(i),0,f["disp_q"],f["conf"]


def generated():
    y,x=np.mgrid[:480,:640]
    q=np.asarray(280+3*y+(x-320)//16,"u2")
    c=np.full(q.shape,2,"u1")
    yield "table",0,q,c
    b=q.copy()
    for a,i,w,h,d in [(1,58,30,44,500),(115,150,110,100,220),(245,26,135,72,200),
                      (409,85,82,184,420),(218,326,114,72,92),(548,247,70,125,190)]:
        b[i:i+h,a:a+w]+=d
    c1=c.copy()
    c1[192:210,143:172]=0
    c1[184:186,112:220]=18
    c1[71:400:13,67:631:8]=1
    b[113:211:23,39:639:7]=65535
    yield "abort_in_replay",4,b,c1
    yield "objects",0,b,c1
    yield "objects_bubbles",1,b,c1
    yield "objects_lines",2,b,c1
    yield "objects_starve",7,b,c1
    yield "framing_error",3,b,c1
    bad=b.copy()
    bad[465,501]=6900
    yield "invalid_code",5,bad,c1
    yield "untrusted",0,b,c*0
    yield "wall",1,np.full_like(q,1500),c
    yield "holes",0,np.full_like(q,65535),c
    a=q.copy()
    # Hundreds of separate measurements. A regular set of valid anchors
    # preserves a dominant support plane. The 256th label must poison output.
    for i in range(10,468,20):
        for j in range(10,628,20):
            a[i:i+10,j:j+10]+=100
    for i in range(32,353,64):
        for j in range(96,545,64):a[i,j]=q[i,j]
    yield "label_limit",0,a,c
    yield "recovered",0,b,c1


def sequence():
    yield from generated()
    yield from wire()


def gold(q,c,mode,votes):
    p=fit(q,c)
    m,f,_=gates(q,c,p)
    topology=filtered(f,votes)
    raw=np.where(topology,np.where(f,m,0),65535).astype("<u2")
    o=objects(topology,m,48,f)
    status=2 if mode==3 else (4 if mode==5 else 0)
    err=8 if status or not p["accepted"] else int(o["overflow"])
    b=p["accepted"]
    plane=[int(b),p["code"] if b else 0,p["score"] if b else 0]
    obj=[]
    if not err:
        for row in o["rows"]:
            if bounds(dict(rows=[row]))!=0:continue
            x,y,u,v,n,s,t,d=row
            bad,*xyz=project((n,2*s+n,2*t+n,d),params(CASES["vga"]))
            check(not bad,"projection")
            obj.append([2*x,2*y,2*u+1,2*v+1,n,*xyz])
    return raw,plane+[status,err,(1<<len(obj))-1,o["total"],o["payload"]],obj


def check_record(folder,spec):
    log=(folder/"run.log").read_text(errors="replace").splitlines()
    check(log and log[-1]=="DONE "+str(len(spec)),"did not retire")
    slots={}
    reports={}
    # DONE carries the number of frames, not a zero-based frame index.
    for line in log[:-1]:
        tag,*nums=line.split()
        vals=list(map(int,nums))
        i=vals[0]
        check(i in range(len(spec)) and i==len(reports),"unexpected frame")
        name,data=spec[i]
        if tag=="R":
            check(vals[1]==len(slots.setdefault(i,[])),"slot index")
            slots[i].append(vals[2:])
        elif tag=="F":
            check(i not in reports and data["mode"]!=4,"duplicate frame")
            check(vals[1:9]==data["summary"],f"{name} {vals} vs {data['summary']}")
            check(slots.get(i,[])==data["slots"],f"{name} {slots.get(i)} vs {data['slots']}")
            first,tail,end=vals[9:]
            check(first>0 and 0<tail<end<54000,"watchdog tail")
            reports[i]=dict(first=first,tail=tail,completion=end)
        else:
            check(tag=="A" and len(vals)==2 and data["mode"]==4 and i not in reports and i not in slots and 0<vals[1]<76800,"abort")
            reports[i]=dict(aborted=vals[1])
    check(len(reports)==len(spec),"missing frame")
    with (folder/"masks.bin").open("rb") as inp:
        for i,(name,data) in enumerate(spec):
            data["timing"]=reports[i]
            if data["mode"]==4:continue
            raw=inp.read(2*76800)
            check(len(raw)==2*76800 and sha256(raw).hexdigest()==data["raster"],"mask mismatch "+name)
        check(not inp.read(1),"trailing mask")
    z=dict(spec)
    for name in ("objects_bubbles","objects_lines","objects_starve","recovered"):
        for f in ("slots","summary","raster"):check(z[name][f]==z["objects"][f],"gap/reset changed data")
    check(z["label_limit"]["summary"][4]==1 and z["objects"]["slots"],"no coverage")
    check(len(spec)==25,"missing generator or wire sample")
    return z


def run(folder,receipt,create):
    check(folder.parent==SIM and re.fullmatch(r"desk_sim_\d{8}_\d{6}_\d{6}",folder.name),"folder")
    build,b=verify(receipt)
    sources=lambda:{p.relative_to(ROOT).as_posix():digest(p) for p in (
        HERE,WIRE,receipt,HERE.with_name("object_wire.py"),HERE.with_name("support_hw.py"),
        HERE.with_name("surface_bank.py"))}
    pins=sources()
    spec=[]
    with (folder/"q.bin").open("xb" if create else "rb") as fh:
        for name,mode,q,c in sequence():
            pix=(q.astype("<u4")+(c.astype("<u4")<<16)).tobytes()
            packet=mode.to_bytes(4,"little")+pix
            if create:fh.write(packet)
            else:check(fh.read(len(packet))==packet,"source mismatch "+name)
            a=dict(input=sha256(pix).hexdigest(),mode=mode)
            if mode!=4:
                raw,s,slots=gold(q,c,mode,b["threshold"])
                a.update(summary=s,slots=slots,raster=sha256(raw.tobytes()).hexdigest())
            spec.append((name,a))
        if not create:check(not fh.read(1),"trailing stimulus")
    if create:
        print(datetime.now(),"start",len(spec),flush=True)
        execute(folder,"run.log",[build/"run.exe"])
    z=check_record(folder,spec)
    check(pins==sources(),"source changed")
    return dict(build=receipt.name,folder=folder.name,sources=pins,physical=False,prototype=True,frames=z,
                artifacts={n:digest(folder/n) for n in ("q.bin","masks.bin","run.log")},
                samples=76800*(len(z)-1),max_tail=max(r["timing"].get("completion",0) for r in z.values()))


def main():
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser()
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--check",type=Path)
    g.add_argument("--build",type=Path)
    a=p.parse_args()
    if a.check:
        path=a.check.resolve()
        check(path.parent==OUT and re.fullmatch(r"desk_sim_\d{8}_\d{6}_\d{6}\.json",path.name),"receipt")
        folder=SIM/path.stem
        pre=OUT/read(path)["build"]
    else:
        folder=SIM/("desk_sim_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        path=OUT/(folder.name+".json")
        pre=a.build.resolve()
    print(folder,flush=True)
    d=run(folder,pre,not a.check)
    if not a.check:save(path,d)
    check(read(path)==d,"receipt changed")
    print("PASS",path,digest(path),d["samples"],d["max_tail"])


if __name__=="__main__":main()
