"""Local exact checks on the split feedback compiled by the FPGA harness.

No assumptions about relative cluster penalties. Equality of a selected
cluster uses H >= previous minimum and C<=63. Equality of a 24-lane block
then follows by distributivity of min. Both the block and the registers
are checked against the scalar recurrence separately in check_feedback.ps1.
"""
from prove_octet import ROOT,TOOL,Path,datetime,os,check,between,module,digest,re,sys,subprocess,json

def pieces(source):
    t=module(source.read_text(encoding="utf-8-sig"),"sgm_min_split_v10")
    mini=between(t,"    function [7:0] min4;","endfunction",True)
    raw=between(t,"            wire [7:0] uncapped=","            (* syn_preserve")
    raw=raw.replace("penalty[7*i+:7]","p2")
    regs=between(t,"            (* syn_preserve=1 *) reg [7:0] normal_reg;","            assign normal[i]")
    caps=between(t,"            (* syn_preserve=1 *) reg [6:0] cap_reg;","            assign ceiling[i]")
    test={}
    test["min4"]=("""
module proof(input [7:0] a0,b0,c0,d0,output bad);
"""+mini+"""
    wire [7:0] x=a0<b0?a0:b0, y=c0<d0?c0:d0;
    assign bad=min4(a0,b0,c0,d0)!=(x<y?x:y);
endmodule
""",0,"ab && ac && ad","ab && ac")
    test["split"]=("""
module proof(input [7:0] best_sum,input [5:0] best_cost,
             input [6:0] global_min,p2,input row_start,output bad);
"""+raw+"""
    wire legal=(global_min<=63 && p2<=44 && best_sum<=best_cost+9'd107 &&
               {1'b0,best_sum}>={2'b0,global_min}+{3'b0,best_cost});
    wire [8:0] a={1'b0,best_sum}-global_min, b={3'd0,best_cost}+p2;
    wire [8:0] ref1=row_start?best_cost:(a<b?a:b);
    wire [7:0] got=uncapped<limited?uncapped:limited;
    assign bad=legal && (got!=ref1 || got>107 || limited>107 || uncapped>170);
endmodule
""",0,"best_sum-{1'b0,global_min}","best_sum+{1'b0,global_min}")
    test["hold"]=("""
module proof(input clk,rst_n,advance,input [7:0] uncapped,input [6:0] cap,output bad);
"""+regs+caps+"""
    reg [14:0] expected;
    always @(posedge clk) begin
        if(!rst_n) expected<=0;
        else if(advance) expected<={uncapped,cap};
    end
    assign bad=expected!={normal_reg,cap_reg};
endmodule
""",4,"else if (advance) cap_reg","else if (!advance) cap_reg")
    cap=between(t,"            wire [7:0] cap=min4(","            (* syn_preserve")
    cap=cap.replace("3*i","0")
    red=between(t,"            assign region[i]=",";",True).replace("3*i","0").replace("region[i]","answer")
    red=red.replace("ceiling[i]","{1'b0,cap[6:0]}")
    test["region"]=("""
module proof(input [7:0] n0,n1,n2,input [6:0] c0,c1,c2,output bad);
"""+mini+"""
    wire [7:0] normal[0:2],bound[0:2];
    assign normal[0]=n0; assign normal[1]=n1; assign normal[2]=n2;
    assign bound[0]=c0; assign bound[1]=c1; assign bound[2]=c2;
    wire [7:0] answer;
"""+cap+red+"""
    wire [7:0] r0=n0<c0?n0:c0,r1=n1<c1?n1:c1,r2=n2<c2?n2:c2;
    wire [7:0] tmp=r0<r1?r0:r1;
    assign bad=answer!=(tmp<r2?tmp:r2);
endmodule
""",0,"bound[0+2],8'hff","bound[0+1],8'hff")
    final=between(t,"    wire [7:0] result=","endmodule")
    test["output"]=("""
module proof(input [7:0] a,b,c,d,output bad);
"""+mini+"""
    wire [7:0] region [0:3];
    assign region[0]=a;assign region[1]=b;assign region[2]=c;assign region[3]=d;
    wire [6:0] global_min;
"""+final+"""
    wire legal=a<=63 || b<=63 || c<=63 || d<=63;
    wire [7:0] ab=a<b?a:b,cd=c<d?c:d;
    assign bad=legal && global_min!=(ab<cd?ab:cd);
endmodule
""",0,"result[5:0]","result[6:1]")
    return test

def run():
    src=ROOT/"hardware/fpga_core/sgm_min_split_v10.v"
    dest=ROOT/".sim_out/v10"/("proof_split_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    dest.mkdir()
    print(dest,flush=True)
    tags={p.name:digest(p) for p in (src,TOOL,Path(__file__),Path(__file__).with_name("prove_octet.py"))}
    cases=pieces(src)
    env=dict(os.environ)
    env["PATH"]=str(TOOL.parent)+";"+str(TOOL.parent.parent/"lib")+";"+env["PATH"]
    evidence={}
    for name,(txt,steps,old,new) in cases.items():
        check(txt.count(old)==1,"not unique "+name)
        for mutation in (False,True):
            label=name+("_mutant" if mutation else "")
            f=dest/(label+".v")
            f.write_text(txt.replace(old,new) if mutation else txt,encoding="utf-8")
            log=dest/(label+".log")
            seq=f" -seq {steps} -set-init-zero -set-at 1 rst_n 0" if steps else ""
            cmd=f"read_verilog -sv {f.name}; prep -top proof -flatten; check -assert; sat -prove bad 0 -timeout 60 -show-inputs"+seq
            with log.open("xb") as out:
                r=subprocess.run([str(TOOL),"-p",cmd],env=env,cwd=dest,stdout=out,stderr=subprocess.STDOUT,timeout=95)
            raw=log.read_bytes()
            expected=b"SAT proof finished - model found: FAIL" if mutation else b"no model found: SUCCESS"
            check(r.returncode==0 and expected in raw and b"out of bounds" not in raw and b"no driver" not in raw,str(log))
            evidence[label]=dict(receipt=digest(log),formula=digest(f),negative=mutation,steps=steps)
        print("PASS",name,"+ negative control",flush=True)
    check(cases==pieces(src),"changed proof")
    (dest/"passed.json").write_text(json.dumps(dict(sources=tags,tests=evidence),sort_keys=True,indent=2),encoding="utf8")

if __name__=="__main__":run()
