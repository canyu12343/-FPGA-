"""Reproduce the unmodified AD frame-boundary defect; check the isolated fix."""
from test_aperture_v10 import (REF,TB,BIN,HERE,ROOT,SIM,OUT,Path,sha,sys,require,np,
               stamp,store,make,schedule,subprocess,os,write)
import re

def reproduce():
    W,H,D,S=34,13,12,1
    d=SIM/("boundary_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    inp,ref=schedule(W,H,D,S,0)
    # The first two frames are adjacent. Next comes a long safe drain interval.
    N=2*W*H
    end=next(i for i,a in enumerate(inp) if i>W*H+3 and (a>>19)==7)
    raw=inp[:end]
    require(sum((e>>20)&1 for e in raw)==N,"unexpected pair")
    second=next(i for i,a in enumerate(raw) if i>10 and a&0x80000)
    require(second==W*H+3 and ((raw[second-1]>>18)&1),"not back-to-back")
    aligned=[k for k in raw if k&(1<<20)]
    cases=dict(isolated=aligned[:W*H]+[1<<21]*135+aligned[W*H:],
            direct=aligned,
            two_bubbles=aligned[:W*H+2]+[1<<21]*2+aligned[W*H+2:],
            partial=aligned[:W*H]+[1<<21]+aligned[W*H:],
            varied=raw)
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    tb=TB.read_text(encoding="utf8")
    baseline=re.sub(r'(?m)^.*dut\.ap_fault.*$',"",tb).replace('emit[4]','emit[1]')
    records=[]
    for label,samples in cases.items():
        for adapted in (False,True):
            path=d/(label+("_guard" if adapted else "_original"))
            path.mkdir()
            (path/"core.v").write_bytes(make(0) if adapted else REF.read_bytes())
            (path/"tb.v").write_text(tb if adapted else baseline,encoding="utf8")
            sig=[0,0,1<<21]+samples+[1<<21]*270
            write(path/"in.hex",sig)
            write(path/"out.hex",ref[:N])
            opts=[f"-Ptb_aperture_v10.{k}={v}" for k,v in dict(W=W,H=H,D=D,S=S,C=len(sig),N=N).items()]
            subprocess.run([BIN/"iverilog.exe","-g2012","-s","tb_aperture_v10",*opts,"-o","sim.vvp",
                           "tb.v","core.v"],cwd=path,env=env,check=True,timeout=40)
            p=subprocess.run([BIN/"vvp.exe","sim.vvp"],cwd=path,env=env,capture_output=True,timeout=50)
            s=(p.stdout+p.stderr).decode("ascii","replace")
            fail=not adapted and label in ("two_bubbles","partial","varied")
            if fail:require(p.returncode and "cost mismatch" in s and "output=442 " in s,s)
            else:require(p.returncode==0 and "PASS pixels=884" in s,s)
            rec=dict(test=label,guard=adapted,expected_failure=fail,code=p.returncode,log=s,
                sha={k:sha(path/k) for k in ("in.hex","out.hex","core.v","tb.v")})
            print(label,adapted,s.splitlines()[0],flush=True)
            records.append(rec)
    print("PASS",store(OUT/(d.name+".json"),dict(input=sha(REF),script=sha(Path(__file__)),records=records)))
if __name__=="__main__":reproduce()

