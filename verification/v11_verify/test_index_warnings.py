"""Extract the real packed-select expressions flagged by PDS, then exercise
their finite control domains. Independent of PDS STA. Known reset inputs only.
"""
import argparse
import re
import os
import subprocess
import sys
from pathlib import Path
from dev_pixels import ROOT,WORK,RESULTS,sha,store,stamp,require

DUT="""module lanes #(parameter DMAX=96, STRICT_C63=1)(output reg ready);
reg [7:0] b3_best_d;
reg [DMAX-1:0] b3_mask;
// selection
integer m,d;
reg target;
initial begin
  ready=0;
  for(d=0;d<256;d=d+1)begin
    b3_best_d=d;
    for(m=0;m<DMAX+5;m=m+1)begin
      b3_mask={DMAX{1'b1}};
      if(m<DMAX) b3_mask[m]=0;
      else case(m-DMAX)
        0:b3_mask=0;
        1:b3_mask={DMAX{1'b1}};
        2:b3_mask={DMAX/2{2'b10}};
        3:b3_mask={DMAX/2{2'b01}};
        4:b3_mask={DMAX{1'bx}};
      endcase
      target=0;
      if(d>0 && d<DMAX-1)target=b3_mask[d-1] && b3_mask[d+1];
      #1;
      if(b3_dm1_idx>=DMAX || b3_dp1_idx>=DMAX || b3_d0_idx>=DMAX ||
         (^b3_dm1_idx)===1'bx || (^b3_dp1_idx)===1'bx || (^b3_d0_idx)===1'bx)
        $fatal(1,"illegal lookup at width=%d d=%d",DMAX,d);
      if(b3_intr_w!==target || b3_has_v_w!==(d<DMAX))$fatal(1,"validity");
      if(d>0 && d<DMAX-1 && (b3_dm1_idx!=d-1 || b3_dp1_idx!=d+1))$fatal(1,"index");
    end
  end
  $display("D%0d OK %0d",DMAX,256*(DMAX+5));
  ready=1;
end
endmodule
module tb;
wire [3:0] ready;
lanes #(32) a(ready[0]);
lanes #(64) b(ready[1]);
lanes #(96) c(ready[2]);
lanes #(128) d(ready[3]);
reg [10:0] x;
reg [4:0] dots;
// badge
integer i,j;
reg ref_bit;
initial begin
 for(i=0;i<2048;i=i+1) for(j=0;j<32;j=j+1)begin
    x=i; dots=j; #1;
    ref_bit=0;
    if(i>=32 && ((i/4)%8)<5) ref_bit=(j>>(4-((i/4)%8)))&1;
    if(text_dot!==ref_bit)$fatal(1,"text x=%d dots=%b",i,dots);
 end
 $display("badge OK 65536");
 wait(&ready);#2;$display("PASS known indices");$finish;
end
endmodule
"""


def read(run):
    require(re.fullmatch(r"(?:cloud|lane)_\d{8}_\d{6}_\d{6}_s[123]",run),"implementation id")
    work=ROOT/".sim_out/pds_v10"/run
    require(work.resolve()==work,"alias")
    files=[work/"src"/name for name in ("sgm_5path_wta_fused.v","view_badge_v11.v")]
    def extract(pos,names):
        code=files[pos].read_text(encoding="utf-8-sig")
        statements=[]
        for name in names:
            lines=re.findall(r"^[ \t]*wire\s+(?:\[[^\]\n]+\]\s+)?"+name+r"\s*=[^;\n]*;",code,re.M)
            require(len(lines)==1,"unrecognized wire "+name)
            statements.append(lines[0].strip())
        return "\n".join(statements)
    s=extract(0,("b3_has_v_w","b3_d0_idx","b3_dm1_idx","b3_dp1_idx","b3_nb_ok","b3_intr_w"))
    h=extract(1,("text_dot",))
    program=DUT.replace("// selection",s).replace("// badge",h)
    return program,{f.name:sha(f) for f in files}


def run(trials):
    inputs={}
    ref=None
    for name in trials:
        code,inputs[name]=read(name)
        require(ref is None or ref==code,"implementation differs")
        ref=code
    root=WORK/("lookup_"+stamp())
    root.mkdir()
    test=root/"tb.sv"
    test.write_bytes(ref.encode("ascii"))
    iv=Path(os.environ.get("IVERILOG",Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))/"bin/iverilog.exe"))
    vvp=iv.with_name("vvp.exe")
    env=dict(os.environ)
    env["PATH"]=os.pathsep.join([str(iv.parent),str(iv.parent.parent/"lib"),env["PATH"]])
    chunks=[]
    for args in ([iv,"-g2012","-s","tb","-o","test.vvp",test],[vvp,"test.vvp"]):
        out=subprocess.run(args,cwd=root,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                           timeout=100)
        print(out.stdout.decode(errors="replace")[-600:])
        require(out.returncode==0,f"lookup test failed {args[0].name} {out.returncode}")
        chunks.append(out.stdout)
    log=root/"sim.log"
    log.write_bytes(b"".join(chunks))
    require(b"PASS known indices" in chunks[-1] and b"badge OK 65536" in chunks[-1] and
            all(f"D{d} OK {256*(d+5)}".encode() in chunks[-1] for d in (32,64,96,128)),"coverage")
    f=RESULTS/(root.name+".json")
    print(f.name,store(f,dict(builds=inputs,code=sha(test),log=sha(log),generator=sha(Path(__file__)),
            tool=sha(iv),known_inputs_only=True,d96=256*101,all_lanes=256*(32+64+96+128+20),badge=65536)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("runs",nargs="+")
    run(p.parse_args().runs)
