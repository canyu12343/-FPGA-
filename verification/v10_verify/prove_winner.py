"""Bit-vector checks on the combinational pieces of the D96 auxiliary minimum.

Extract the code under test from the actual RTL. No solver assumptions about
pixel traces. The scalar bound is a consequence of the path recurrence:
h_i >= m, C_i <= 63, and at a previous winner h_i = m.
"""
from pathlib import Path
import os,subprocess,hashlib,re
from datetime import datetime

ROOT=Path(__file__).resolve().parents[2]
RTL=ROOT/"hardware/fpga_core/sgm_min_winner_v10.v"
TOOL=Path("D:/cerc01/oss-cad-suite/bin/yosys.exe")
def prove():
    run=ROOT/".sim_out/v10"/("proof_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    run.mkdir(parents=True)
    print(run,flush=True)
    source=RTL.read_bytes()
    text=source.decode()
    def cut(a,b):
        if text.count(a)!=1:raise ValueError("unclear RTL region")
        return text[text.index(a):text.index(b,text.index(a))]
    mini=cut("    function [7:0] min4;","    wire [7:0] leaf")
    body=cut("        for(g=0;g<6;g=g+1) begin: play","endmodule")
    select=cut("            wire [7:0] limit=","            (* syn_preserve")
    decision=re.findall(r"cached <= row_start \? (.*?);",text)
    if len(decision)!=1:raise ValueError("missing decision")
    scalar=select.replace("penalty[7*(g/2)+:7]","p2")
    cases={
    "minimum":"""
module proof(input [7:0] a,b,c,d,output bad);
""" + mini + """
    wire [7:0] ab = a < b ? a:b;
    wire [7:0] cd = c < d ? c:d;
    assign bad = min4(a,b,c,d)!=(ab < cd ? ab:cd);
endmodule
""",
    "clamp":"""
module proof(input [7:0] s,c, input [6:0] p2,global_min, input row_start, output bad);
""" + scalar + """
    wire [5:0] got=row_start ? """ +decision[0]+""";
    wire [8:0] high={1'b0,c}+p2;
    wire [8:0] difference={1'b0,s}-global_min;
    wire [8:0] exact=row_start ? c : (difference<high ? difference:high);
    wire allowed=(c<=63 && global_min<=63 && p2<=44 &&
          ({1'b0,s}>={1'b0,c}+global_min) && ({1'b0,s}<={1'b0,c}+9'd107));
    assign bad=allowed && got!=(exact>63 ? 9'd63:exact);
endmodule
""",
    "winner":"""
module proof(input [35:0] a,output bad);
    wire [5:0] region [0:5];
    wire [5:0] beat [0:5];
    wire [5:0] picked [0:5];
    wire [6:0] global_min;
    genvar g,j;
    generate
        for(g=0;g<6;g=g+1)begin: spread
            assign region[g]=a[6*g+:6];
        end
""" + body + """
    integer i;
    reg [5:0] value;
    always @* begin
        value=63;
        for(i=0;i<6;i=i+1) if(value>a[i*6+:6])value=a[i*6+:6];
    end
    assign bad = {1'b0,value}!=global_min;
endmodule
"""}
    env=dict(os.environ)
    env["PATH"]=str(TOOL.parent)+";"+str(TOOL.parent.parent/"lib")+";"+env["PATH"]
    for name,s in cases.items():
        path=run/(name+".v")
        path.write_text(s,encoding="ascii")
        cmd=f"read_verilog -sv {path.name}; prep -top proof -flatten; check -assert; sat -verify -prove bad 0 -timeout 100 -show-inputs"
        log=run/(name+".log")
        with log.open("wb") as f:
            result=subprocess.run([str(TOOL),"-p",cmd],cwd=run,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=140)
        if result.returncode or b"no model found: SUCCESS" not in log.read_bytes():raise ValueError(str(log))
        print("PASS",name,flush=True)
    if source!=RTL.read_bytes():raise ValueError("changed source")
    (run/"rtl.sha256").write_text(hashlib.sha256(source).hexdigest()+"\n")
if __name__=="__main__":prove()
