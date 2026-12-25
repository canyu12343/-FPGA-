"""Exhaustive modulo-128 addressing proof and an inductive bank-word step.

Proven for each Q6 code, all 128 pointer positions and every bank residue.
Whole RTL simulation separately checks warm-up, bubbles, resets, control,
RAM history and the complete 48-bit output bus.
"""
from pathlib import Path
import json,sys,hashlib,os,subprocess,re
from datetime import datetime
from prove_winner import ROOT,TOOL
def insist(b,msg):
    if not b:raise ValueError(msg)
def one(text,start):
    rows=[x.strip() for x in text.splitlines() if x.lstrip().startswith(start)]
    insist(len(rows)==1,start)
    return rows[0]

def source(base,bank):
    lag=one(bank,"wire [6:0] lag")
    newest=one(bank,"wire [3:0] newest_lag")
    age=one(bank,"wire [2:0] age")
    candidate="\n".join(one(base,s) for s in ("wire [16:0] q_plus_32","wire [10:0] d_cand_w",
        "wire [6:0]  lag_oldest","wire [6:0]  base_addr"))
    choose=one(base,"slot_sel =")
    insist("history[0] <= column;" in bank and "history[j] <= history[j-1];" in bank and
            "history[read_age]" in bank and "read_age <= age;" in bank and
            "if (write_lo == b[3:0])" in bank and "j=1;j<8;j=j+1" in bank, "changed history")
    return """module proof(input [6:0] a2_wptr_prev,input [15:0] a2_q,input [3:0] bi,output bad);
    wire [15:0] q6=a2_q;
    wire [3:0] b=bi;
    wire [3:0] write_lo=a2_wptr_prev[3:0];
    """+candidate+"\n wire [2:0] "+choose+"\n"+lag+"\n"+newest+"\n"+age+"""
    // After this write, a residue numerically greater than write_lo
    // still has its newest data one ring row earlier.
    wire [2:0] last=a2_wptr_prev[6:4] - {2'b0,(bi>write_lo)};
    wire [2:0] replica=last-age;
    assign bad=slot_sel!=replica;
endmodule
"""

def prove():
    base=ROOT/"hardware/fpga_core/zncc11_refine_v6.v"
    bank=ROOT/"hardware/fpga_core/zncc_bank_v10.v"
    run=ROOT/".sim_out/v10"/("bank_proof_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    run.mkdir()
    print(run,flush=True)
    main=source(base.read_text(encoding="utf8"),bank.read_text(encoding="utf8"))
    step="""module proof(input [7:0] old,input [2:0] last,j,input write,bit_in,output bad);
        // Logical j represents ring row (last-j) mod 8. After a local
        // push, advance last, overwrite that one physical row, then compare.
        wire [2:0] previous_j=j-1;
        wire [2:0] next_last=last+write;
        wire [2:0] dest=next_last-j;
        wire [2:0] before_index=last-previous_j;
        wire [2:0] held_index=last-j;
        wire logical_value=write?(j==0?bit_in:old[before_index]):old[held_index];
        wire expected=(write&&dest==next_last)?bit_in:old[dest];
        assign bad=expected!=logical_value;
    endmodule
"""
    cases={"address":main,"induction":step}
    for name,a,b in (("round","q6[5]","q6[4]"),("residue","newest_lag >","newest_lag >="),
                     ("offset","7'd11 +","7'd10 +")):
        insist(main.count(a)==1,"mutation target "+name)
        cases[name]=main.replace(a,b)
    env=dict(os.environ)
    env["PATH"]=f"{TOOL.parent};{TOOL.parent.parent/'lib'};"+env["PATH"]
    evidence={}
    digest=lambda path:hashlib.sha256(path.read_bytes()).hexdigest()
    for name,src in cases.items():
        file=run/(name+".v")
        file.write_text(src,encoding="ascii")
        cmd=f"read_verilog -sv {file.name}; prep -top proof -flatten; check -assert; sat -prove bad 0 -timeout 90 -show-inputs"
        log=run/(name+".log")
        with log.open("wb") as f:
            job=subprocess.run([str(TOOL),"-p",cmd],cwd=run,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=120)
        positive=name in ("address","induction")
        expected=b"no model found: SUCCESS" if positive else b"model found: FAIL"
        insist(job.returncode==0 and expected in log.read_bytes(),"invalid proof "+str(log))
        print("PASS",name,"equivalent" if positive else "counterexample",flush=True)
        evidence[name]=dict(source=digest(file),proof=digest(log),equivalent=positive)
    result=dict(source={r.name:digest(r) for r in [base,bank,Path(__file__)]},evidence=evidence)
    (run/"proof.json").write_text(json.dumps(result,indent=2,sort_keys=True),encoding="utf8")
if __name__=="__main__":prove()
