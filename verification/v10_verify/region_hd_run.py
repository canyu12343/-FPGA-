"""Signed read-only pixel comparison plus independent integrated 720p CCL oracle."""
from region_hd_build import (folder,verified,verify,sha,sys,Path,HERE,write,get,json,require,OUT,REF)
from frontier_eval_v10 import np,checksum,label_stats
import subprocess,os,time,zlib
from datetime import datetime

def counters(line):
    values={}
    for field in line.split():
        k,v=field.split("=")
        require(k not in values,"duplicate field")
        values[k]=v if k=="crc32" else float(v) if k=="fps_at_100M" else int(v)
    return values

def oracle(q,num):
    require(not np.any((q!=65535)&(q>6144)),"illegal reference")
    count,ranks=label_stats(q,(q>=576)&(q<=6144),128)
    data=dict(locator=num,regions=count,pop=int(np.count_nonzero((q>=576)&(q<=6144))),
              largest=0,hash=checksum(ranks),valid=1,error=0,mask=(1<<len(ranks))-1,
              x0=0,y0=0,x1=0,y1=0,X=0,Y=0,Z=0)
    if ranks:
        _,a,b,c,d,n,sx,sy,sd=ranks[0]
        z=2250240*n//sd
        def project(s,origin):
            delta=s//n-origin
            return (abs(delta)*z//1172)*(-1 if delta<0 else 1)
        data.update(largest=n,x0=a,y0=b,x1=c,y1=d,X=project(sx,640),Y=project(sy,360),Z=z)
    return data

def audit(n,frames,live=False):
    d=folder(n)
    r=verify(n,not live)
    src,index,old=verified()
    log=d/f"compare_{frames}.log"
    lines=log.read_text(encoding="utf-8-sig").splitlines()
    require(lines[0]=="grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730","grid")
    if not live:require(len(lines)==2*frames+2 and lines[-1]=="END_BYTE_COMPARE","did not finish")
    result=[]
    for i in range(min((len(lines)-1)//2,frames)):
        j=i+1
        loc=counters(lines[2*j-1])
        row=counters(lines[2*j])
        oldrow=old["samples"][i]
        oldstatus=oldrow["status"]
        skip={"cycles","fps_at_100M","drain"}
        require(row.keys()==oldstatus.keys() and all(row[k]==oldstatus[k] for k in row if k not in skip),
                "changed count "+str([k for k in row if k not in skip and row[k]!=oldstatus.get(k)]))
        require(row["cycles"]==921600+row["drain"]<=950000 and row["input_end"]==921600 and
                row["ok"]==1 and not row["drop"] and not row["bad"],"pixel rate")
        target=src/f"depth_{j:03d}.bin"
        require(sha(target)==oldrow["sha"],"reference changed")
        q=np.fromfile(target,"<u2",count=921600,offset=2*921600).reshape(720,1280)
        expected=oracle(q,j)
        require(loc==expected,"wrong result "+str((j,loc,expected)))
        result.append(dict(seq=j,cycles=row["cycles"],prior_error=oldrow["locator"]["error"],
              sha=oldrow["sha"],crc32=row["crc32"],locator=loc))
    if result:
        print(len(result),"frames validated. Old errors",sum(a["prior_error"] for a in result),
              "new errors",sum(a["locator"]["error"] for a in result),
              "cycles",sorted(set(a["cycles"] for a in result)),flush=True)
    if live:return
    require(len(result)==frames,"population")
    if frames==84:
        for a,b in ((83,1),(84,80)):
            require(dict(result[a-1]["locator"],locator=b)==result[b-1]["locator"],"CCL history bleed")
    p=OUT/(n+"_"+str(frames)+".json")
    report=dict(engine=n,stage=r["stage"],simulator=sha(d/"obj/check.exe"),sources=sha(d/"design.json"),
        controller=sha(Path(__file__)),mask=sha(HERE/"frontier_eval_v10.py"),pack=sha(HERE/"test_frontier_v10.py"),
        train_only=True,metric_verified=False,board=False,frames=frames,log=sha(log),
        nodes=result,reference=REF,byte_compare=frames*921600*6,sha=sha(OUT/(REF+".json")))
    if not p.exists():write(p,json.dumps(report,sort_keys=True,indent=2).encode())
    require(get(p)==report,"receipt changed")
    print("PASS",p.name,sha(p),flush=True)

def run(n,frames):
    require(frames in (1,4,84),"unknown test")
    verify(n)
    d=folder(n)
    exe=d/"obj/check.exe"
    src,idx,base=verified()
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    start=time.perf_counter()
    with (d/f"compare_{frames}.log").open("xb") as f:
        subprocess.run([exe,str(frames),src],cwd=d,env=env,stdout=f,check=True,timeout=4*3600)
    print("sim time",time.perf_counter()-start,flush=True)
    audit(n,frames)

if __name__=="__main__":
    n,f=sys.argv[1],int(sys.argv[2])
    if sys.argv[3:]==["--audit"]:audit(n,f)
    elif sys.argv[3:]==["--partial"]:audit(n,f,True)
    elif len(sys.argv)==3:run(n,f)
    else:raise ValueError("arguments")
