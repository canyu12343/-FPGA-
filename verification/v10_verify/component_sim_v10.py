"""Check unchanged on-chip remap L/R, Q6, confidence and exact new CCL.

All pixels are generated procedurally. Only the independent statistics
and digests cross this diagnostic. No camera or dataset enters this test.
"""
from component_sim_build import verify,sha,digest,Path,sys,need,json,ROOT,HERE,path
from row_sim_v10 import (np,cv2,make,OUT,stamp,store,os,subprocess,struct,H,W,check as check_grid)
from frontier_eval_v10 import label_stats,checksum,mask
import re

def reference(cfg):
    c=json.loads((path(cfg["parent"])/"component.json").read_bytes())
    r=path(c["parent"])
    gate=json.loads((r/"row_preflight.json").read_bytes())
    evidence=OUT/gate["sim"]
    need(evidence.resolve().parent==OUT and sha(evidence)==gate["sim_hash"] and
         gate["source"]==sha(r/"row.json")==c["parent_manifest"],"expected grid evidence")
    b=json.loads(evidence.read_bytes())
    prev=check_grid(b,b["name"])
    need(prev["parent"]==r.name and prev["grid"]==cfg["grid"]==c["grid"],"wrong reference")
    return b,{k:sha(HERE/(k+".py")) for k in
              ("component_sim_v10","row_sim_v10","frontier_eval_v10","test_frontier_v10")}|{
            "grid_proof":sha(evidence),"grid_gate":sha(r/"row_preflight.json")}

def compute(q):
    fg=mask(q)
    count,ranks=label_stats(q,fg,16)
    return dict(fg=int(fg.sum()),components=count,largest=ranks[0][5] if ranks else 0,
                crc=checksum(ranks),hits=(1<<len(ranks))-1)

def simulate(n,space,ids):
    d,p,cfg=verify(n)
    coeff=cfg["grid"]["coefficients"]
    data=b"".join(np.stack(make(i,coeff),axis=2).tobytes() for i in ids)
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    r=subprocess.run([p,str(len(ids)),str(space)],input=data,capture_output=True,
                     cwd=d,env=env,timeout=1800)
    u=r.stdout
    stride=40+W*H*5
    need(r.returncode==0 and u.endswith(b"DRAINED") and len(u)==stride*len(ids)+7,
         "core failure "+str((r.returncode,len(u),r.stderr[-200:])))
    verify(n)
    rows=[]
    for j,k in enumerate(ids):
        pos=stride*j
        magic,index,t,stalls,fg,flags,count,largest,crc,hits=struct.unpack_from("<10I",u,pos)
        need((magic,index)==(0x56314351,j) and not stalls and not flags,"invalid frame")
        raw=u[pos+40:pos+stride]
        v=np.frombuffer(raw,dtype="u1").reshape(H,W,5)
        q=v[:,:,0].astype("u2")+(v[:,:,1].astype("u2")<<8)
        observed=dict(fg=fg,components=count,largest=largest,crc=crc,hits=hits)
        expected=compute(q)
        need(observed==expected,"region mismatch "+str((observed,expected)))
        row=dict(site=k,elapsed=t,stalls=stalls,flags=flags,sha=digest(raw),observed=observed,oracle=expected)
        rows.append(row)
        print("CADENCE",space,k,t,count,largest,hits,"%08x"%crc,flush=True)
    return rows

def check(data,n):
    d,p,cfg=verify(n)
    b,binding=reference(cfg)
    need(data["name"]==n and data["manifest"]==sha(d/"manifest.json") and data["binary"]==sha(p) and
         data["image"]==cfg["parent"] and data["inputs"]==binding and data["synthetic"]
         and not data["metric"],"changed proof")
    for key in ("full","lines"):
        actual,ref=data[key],b[key]
        need(len(actual)==len(ref),"population")
        for a,g in zip(actual,ref):
            need(a["observed"]==a["oracle"] and a["observed"]["fg"]==g["fg"] and
                 a["site"]==g["site"] and a["sha"]==g["sha"] and
                 a["stalls"]==a["flags"]==0 and W*H<=a["elapsed"]<895000,
                 "pixels, statistics, or budget")
    need(data["full"][0]==data["full"][-1] and
         all(dict(a,elapsed=b["elapsed"])==b for a,b in zip(data["full"],data["lines"])),
         "schedule dependence")
    return cfg

def run(n):
    d,p,cfg=verify(n)
    b,binding=reference(cfg)
    full=simulate(n,0,[0,1,2,3,0])
    lines=simulate(n,1829,[0,1])
    data=dict(name=n,manifest=sha(d/"manifest.json"),binary=sha(p),image=cfg["parent"],
              inputs=binding,synthetic=True,metric=False,full=full,lines=lines)
    out=OUT/("component_engine_"+stamp()+".json")
    print(out.name,store(out,data),flush=True)
    check(data,n)
    print("PASS 7 VGA frames. Exact pixel streams + independent SAUF statistics.")

if __name__=="__main__":run(sys.argv[1])
