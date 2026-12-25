"""Small compositional SAT checks on the exact RTL in two PDS input snapshots.

They validate arithmetic and local pipeline behavior. This is not a formal
proof of the entire design or any external CDC condition.
"""
from prove_winner import ROOT,TOOL,Path,subprocess,hashlib,re,os,datetime
import json,sys

def check(pass_,why):
    if not pass_:raise ValueError(why)
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def between(s,left,right,keep=False):
    check(s.count(left)==1,left)
    a=s.index(left)
    b=s.index(right,a)
    return s[a:b+(len(right) if keep else 0)]
def module(txt,name):
    return between(txt,"module "+name+"(","endmodule",True)

def pieces(octet,vertical):
    for run in (octet,vertical):check(re.fullmatch(r"\d{8}_\d{6}_\d{3}",run),"snapshot id")
    top=ROOT/".sim_out/pds_v10"
    h="sgm_feedback_v6.v"
    r="sgm_5path_wta_fused.v"
    a,b=(top/p/"src/fpga_core" for p in (octet,vertical))
    inputs=[a/h,b/h,b/r,ROOT/"hardware/fpga_core/sgm_vertical_v9.v",ROOT/"hardware/fpga_core/sgm_min_octet_v9.v",Path(__file__)]
    signature={str(p.relative_to(ROOT)):digest(p) for p in inputs}
    read=lambda f:f.read_text(encoding="utf-8-sig")
    feedback=read(a/h)
    check(read(b/h)==feedback and "sgm_min_octet_v9 aux" in feedback and
          "parameter MIN_CACHE = 1" in feedback,"wrong feedback")
    small=module(feedback,"sgm_min_octet_v9")
    check(small==module(read(inputs[4]),"sgm_min_octet_v9"),"different cache")
    original=between(feedback,"    function [DMAX*PW-1:0] merge_par_hm_p2rep;","endfunction",True)
    # Explicitly specialize one iteration. A procedural variable indexed
    # part-select makes Yosys consider non-existent, negative bit indices
    # when inferring a one-lane function with the original eight-lane loop.
    selected=between(original,"                        cv_d =","normalized[6:0];",True)
    selected=selected.replace("[d*PW +: PW]","[6:0]").replace("[d*6 +: 6]","[5:0]").replace("[cl*7 +: 7]","[6:0]")
    check("d*" not in selected and "cl*" not in selected,"unspecialized lane")
    original=original[:original.index("            for (cl")] + selected + "\n end\n end\n endfunction"
    pipe=between(read(b/r),"module sgm_vertical_v9 #(","endmodule",True)
    check(pipe==between(read(inputs[3]),"module sgm_vertical_v9 #(","endmodule",True),"different pipeline")
    mini=between(small,"    function [7:0] min4;","endfunction",True)
    clamp=between(small,"            wire [7:0] limit=","            (* syn_preserve").replace("penalty[7*i+:7]","p2")
    value=re.findall("cache<=row_start (.*?);",small)
    check(len(value)==1,"bad decision")
    last=between(small,"    wire [6:0] a=regions","endmodule")
    trials={}
    trials["merge"]=("""
module proof(input [5:0] cost, input [6:0] h,m,p2,input row_start,output bad);
    localparam DMAX=1,PW=7,N_CLUST=1,PARALLEL_CAP=1;
"""+original+"""
    wire [6:0] got=merge_par_hm_p2rep(row_start,cost,h,m,p2);
    wire [8:0] inc={2'b0,h}-{2'b0,m};
    wire [8:0] want={3'b0,cost}+(row_start?0:(inc<p2?inc:p2));
    assign bad=(p2<=44 && h<=107 && h>=m && m<=63) &&
        (got!=want || got>107 || (h==m && got>63));
endmodule
""",0)
    trials["min4"]=("""
module proof(input [7:0] a,b,c,d,output bad);
"""+mini+"""
    wire [7:0] lo=a<=b?a:b;
    wire [7:0] hi=c<=d?c:d;
    assign bad=min4(a,b,c,d)!=(lo<hi?lo:hi);
endmodule
""",0)
    trials["octet"]=("""
module proof(input [7:0] best_cost,best_sum,input [6:0] p2,global_min,input row_start,output bad);
"""+clamp+"""
    wire [6:0] got=row_start """+value[0]+""";
    wire [8:0] lo={1'b0,best_sum}-global_min, hi={1'b0,best_cost}+p2;
    wire [8:0] want=row_start ? best_cost : (lo<hi?lo:hi);
    wire legal=global_min<=63 && best_cost<=63 && p2<=44 &&
        {1'b0,best_sum}>=({1'b0,best_cost}+global_min) &&
        {1'b0,best_sum}<=({1'b0,best_cost}+9'd107);
    assign bad=legal && (got!=want || got>107);
endmodule
""",0)
    trials["last"]=("""
module proof(input [6:0] x,y,z,output bad);
    wire [7:0] regions[0:2];
    wire [6:0] global_min;
    assign regions[0]=x;
    assign regions[1]=y;
    assign regions[2]=z;
"""+last+"""
    wire [6:0] tmp=x<y?x:y;
    assign bad=global_min!=(tmp<z?tmp:z);
endmodule
""",0)
    trials["vertical"]=(pipe+"""
module proof(input clk,rst_n,take,edge_row,input [17:0] prev,cost,input [6:0] p2,output bad);
    reg [17:0] cost1;
    reg [20:0] expect1;
    reg known;
    wire [20:0] got;
    sgm_vertical_v9 #(.DMAX(3),.P1(8)) dut(clk,rst_n,take,edge_row,prev,p2,cost1,got);
    wire [20:0] want;
    genvar i;
    generate for(i=0;i<3;i=i+1)begin: reference
       wire [7:0] c={2'b0,prev[i*6+:6]};
       wire [7:0] l,r;
       if (i==0)assign l=255;
       else assign l={2'b0,prev[(i-1)*6+:6]}+8;
       if (i==2)assign r=255;
       else assign r={2'b0,prev[(i+1)*6+:6]}+8;
       wire [7:0] sides=l<=r?l:r;
       wire [7:0] own=c<=p2?c:p2;
       wire [7:0] penalty=sides<=own?sides:own;
       assign want[i*7+:7]={2'b0,cost[i*6+:6]}+(edge_row?8'd0:penalty);
    end endgenerate
    always @(posedge clk)begin
        if(!rst_n)begin cost1<=0; expect1<=0; known<=1; end
        else if(take)begin cost1<=cost; expect1<=want; known<=1; end
    end
    assign bad=known && got!=expect1;
endmodule
""",4)
    return trials,signature

def run(o,v):
    d=ROOT/".sim_out/v10"/("proof_octet_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d,flush=True)
    trials,sources=pieces(o,v)
    env=dict(os.environ)
    env["PATH"]=str(TOOL.parent)+";"+str(TOOL.parent.parent/"lib")+";"+env["PATH"]
    evidence={}
    negative={}
    for name,(body,ticks) in trials.items():
        p=d/(name+".v")
        p.write_text(body,encoding="utf8")
        log=d/(name+".log")
        options=" -seq 4 -set-at 1 rst_n 0 -set-init-zero" if ticks else ""
        cmd=f"read_verilog -sv {p.name}; prep -top proof -flatten; check -assert; sat -verify -prove bad 0 -timeout 90 -show-inputs"+options
        with log.open("xb") as f:
            result=subprocess.run([str(TOOL),"-p",cmd],cwd=d,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=125)
        check(result.returncode==0 and b"no model found: SUCCESS" in log.read_bytes()
              and b"out of bounds" not in log.read_bytes() and b"no driver" not in log.read_bytes(),str(log))
        # Require an actual counterexample for each injected defect.
        changes=dict(merge=("!threshold[7]","threshold[7]"),min4=("ab && ac && ad","ab && ac"),
                     octet=("best_sum[6:0]-global_min","best_sum[6:0]+global_min"),
                     last=("!ac && !bc","!ac && bc"),vertical=("cap==0 ? 7'd0","cap==0 ? 7'd1"))
        old,new=changes[name]
        check(body.count(old)==1,"mutation location "+name)
        alt=d/(name+"_fault.v")
        alt.write_text(body.replace(old,new),encoding="utf8")
        fault=d/(name+"_fault.log")
        with fault.open("xb") as f:
            witness=subprocess.run([str(TOOL),"-p",cmd.replace(p.name,alt.name).replace("sat -verify","sat")],
                                   cwd=d,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=125)
        check(witness.returncode==0 and b"model found: FAIL" in fault.read_bytes(),str(fault))
        negative[name]=dict(test=digest(alt),log=digest(fault))
        evidence[name]=dict(steps=ticks,test=digest(p),receipt=digest(log))
        print("PASS",name,flush=True)
    check((trials,sources)==pieces(o,v),"changed sources")
    body=dict(sources=sources,tool=digest(TOOL),octet=o,vertical=v,proofs=evidence,caught=negative)
    (d/"passed.json").write_text(json.dumps(body,sort_keys=True,indent=2),encoding="utf8")
if __name__=="__main__":run(*sys.argv[1:])
