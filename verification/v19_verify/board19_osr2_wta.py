"""D96 masked winner and Q6 checks on mapped PG2L200H logic.

Propagate packed test bits from the B2 register cut to B3d. Only data D
pins are followed at valid stages. Check CE and clock at every cut. This
is a functional sample, independent of physical timing and stall proofs.
"""
import argparse
from collections import Counter
from functools import lru_cache
import json
import mmap
from pathlib import Path
import random
import re

from board19_osr2_audit import netlist,regs,wires,VM,adapter,mask_cone,structure
from board19_pins import check, raw, sha, create, OUT

N=2048
ALL=(1<<N)-1
X=(0,0)
LOW=(0,ALL)
HIGH=(ALL,0)


def vectors():
    # Each bit in a Python integer is one independent test vector.
    rng=random.Random(291941)
    signals={}
    expected={}
    count=Counter()
    def put(target,key,n,value):
        for b in range(n):
            net=f"{key}[{b}]" if n>1 else key
            target[net]=target.get(net,0)|(((value>>b)&1)<<test)
    for test in range(N):
        winner=test%96
        group=test//96
        if group==0:
            mask=0
            c=[winner]*96
        elif group==1:
            mask=1<<winner
            c=[0]*96
            c[winner]=535
        elif group==2:
            mask=(1<<96)-1
            c=[54]*96
            c[winner]=51
        elif group==3:
            mask=(1<<96)-1
            c=[9]*96
            c[winner]=5
        elif group==4:
            mask=(1<<96)-1
            c=[97]*96
        elif group in (5,6):
            mask=((1<<96)-1)^(1<<((winner+(-1 if group==5 else 1))%96))
            c=[14]*96
            c[winner]=0
        else:
            mask=rng.getrandbits(96) if group%2 else (1<<96)-1
            c=[rng.randrange(536) for _ in range(96)]
        best,d=min(((v,i) for i,v in enumerate(c) if (mask>>i)&1),default=(1023,255))
        runner=min((v for i,v in enumerate(c) if abs(i-d)>1 and (mask>>i)&1),default=1023)
        exists=d<96
        unique=exists and (runner==1023 or runner-best>=4)
        interior=0<d<95 and ((mask>>(d-1))&5)==5
        value=64*d if exists else 65535
        if interior:
            lo,hi=c[d-1],c[d+1]
            g=max(lo,hi)-best
            if g:
                value+=((abs(lo-hi)*32+g//2)//g)*(-1 if lo<hi else 1)
        count["invalid" if not exists else ("d0" if d==0 else "d95" if d==95 else "other")]+=1
        if unique: count["unique"]+=1
        if interior: count["interior"]+=1
        if exists and value<64*d: count["minus"]+=1
        if exists and value>64*d: count["plus"]+=1
        put(signals,"rb1_mask",96,mask)
        put(signals,"s5_comb",960,sum(v<<(10*i) for i,v in enumerate(c)))
        put(expected,"b3_min_c",10,best)
        put(expected,"b3b_intr",1,interior)
        word=(d<<26)|(value<<10)|(int(unique)<<1)|int(exists)
        put(expected,"b3d_word",34,word)
    for j in range(2,10):
        del expected[f"b3d_word[{j}]"]  # forwarded luma, out of scope
    check(set(count)=={"invalid","d0","d95","other","unique","interior","minus","plus"},"coverage")
    return {k:(a,ALL^a) for k,a in signals.items()},expected,dict(count)


def mux(sel,lo,hi):
    if sel==LOW: return lo
    if sel==HIGH: return hi
    return tuple((sel[1]&a)|(sel[0]&b)|(a&b) for a,b in zip(lo,hi))


def attach(path,net):
    # Some LUTs are packed outside the original logic hierarchy. Follow
    # named ports in both directions and retain only complete mappings.
    def instance(parent,kind,inst):
        body=netlist(net,parent)
        sig,=re.findall(r"^ +"+kind+r" +"+inst+r" +\(([^;]+)\);",body,re.M)
        return wires(sig)
    up=instance("stereo_vision_top","sgm_5path_wta_fused","u_sgm_fused")
    up2=instance("contest_path_v9","stereo_vision_top","vision")
    up3=instance("contest_board_v9","contest_path_v9","engine")
    rev={}
    for name,parent in up.items():
        dst=up3.get(up2.get(parent))
        if dst and re.fullmatch(r"\\?[\w/]+",dst):
            rev[dst]=name if dst not in rev else None
    body=netlist(net,"contest_board_v9")
    additions=[]
    for cell in re.finditer(r"\bGTP_LUT\w* +[^;]+;",body):
        chunk=cell[0]
        pins=wires(chunk)
        if not rev.get(pins.get("Z")):continue
        if not all(rev.get(v) or not v or "'" in v for k,v in pins.items() if k!="INIT"):
            continue
        additions.append(re.sub(r"(\.(?:Z5?|I\d) +\()([^)]*)\)",
                         lambda m:m[1]+rev.get(m[2].strip(),m[2])+")",chunk))
    return path+"\n"+"\n".join(additions)


def feedback_vectors(path):
    """Test the combinational next state in both actual D96 instances."""
    signals={}
    expected={}
    rng=random.Random(114102)
    prev=[0]*96
    totals=Counter()
    def put(store,name,width,value):
        for i in range(width):
            k=f"{name}[{i}]" if width>1 else name
            store[k]=store.get(k,0)|(((value>>i)&1)<<n)
    for n in range(N):
        first=n%2==0 if n<192 else n%43==0
        p2=44 if n<194 else rng.randrange(12,45)
        if n<194:
            c=[63]*96
            if first: c[n//2]=0
        else:
            c=[rng.randrange(64) for _ in range(96)]
        m=min(prev)
        nxt=[]
        for i,v in enumerate(c):
            h=min(prev[i],prev[i-1]+8 if i else 127,prev[i+1]+8 if i<95 else 127)
            nxt.append(v if first else v+min(h-m,p2))
            if not first and h+v>=128: totals["wide"]+=1
            if not first and h-m>p2: totals["capped"]+=1
        if first: totals["rows"]+=1
        check(max(nxt)<=107 and min(nxt)<=63,"oracle bound")
        put(signals,"out_path_vec",672,sum(v<<(7*i) for i,v in enumerate(prev)))
        put(signals,"in_cost_vec",576,sum(v<<(6*i) for i,v in enumerate(c)))
        put(signals,"in_p2_rep",84,sum(p2<<(7*i) for i in range(12)))
        put(signals,"in_row_start",1,first)
        put(expected,"out_path_vec",672,sum(v<<(7*i) for i,v in enumerate(nxt)))
        prev=nxt
    copies=re.findall(r"^ +input (\\engine/vision/u_sgm_fused/[fr]p_rs_\d+) ",path,re.M)
    check(len(copies)==20,"row start copies")
    for copy in copies:
        signals[copy]=signals["in_row_start"]
    return {k:(a,ALL^a) for k,a in signals.items()},expected,dict(totals)


def evaluate(path,feedback=False):
    ff=regs(path)
    q={p["Q"]:(k,name,p) for name,(k,p) in ff.items()}
    driver={}
    for m in re.finditer(r"\b(GTP_\w+) +[^;]+;",path):
        if not m[1].startswith("GTP_DFF"):
            for pin,net in re.findall(r"\.(Z5?|COUT|O) +\(([^)]+)\)",m[0]):
                driver[net.strip()]=(m.start(),m.end(),pin)
    signals,expected,coverage=feedback_vectors(path) if feedback else vectors()
    active=set()
    observed=set()
    registers=set()
    inputs=set()
    other=set()
    def lut(table,pins):
        if not pins:
            return HIGH if table&1 else LOW
        size=1<<(len(pins)-1)
        low=table&((1<<size)-1)
        high=table>>size
        if low==high:
            return lut(low,pins[:-1])
        sel=get(pins[-1])
        if sel==LOW: return lut(low,pins[:-1])
        if sel==HIGH: return lut(high,pins[:-1])
        return mux(sel,lut(low,pins[:-1]),lut(high,pins[:-1]))
    def logic(name):
        i,j,pin=driver[name]
        observed.add(i)
        body=path[i:j]
        kind=body.split()[0]
        ports=wires(body)
        if kind in ("GTP_MUX2LUT7","GTP_MUX2LUT8"):
            return mux(get(ports["S"]),get(ports["I0"]),get(ports["I1"]))
        width,base,rawval=re.search(r"\.INIT\((\d+)'([hb])([0-9a-fA-F]+)\)",body).groups()
        table=int(rawval,16 if base=="h" else 2)
        if kind=="GTP_LUT6CARRY":
            carry=get(ports["CIN"])
            pins=[ports[f"I{k}"] for k in range(5)]
            def bank(high):
                return lut((table>>(32 if high else 0))&0xffffffff,pins)
            if pin=="COUT":
                direct=get(ports["I5"]) if ports["I5_TO_CARRY"]=='"TRUE"' else bank(True)
                return mux(bank(False),direct,carry)
            check(pin=="Z","carry pin")
            sel=get(ports["I5"]) if ports["I5_TO_LUT"]=='"TRUE"' else carry
            return mux(sel,bank(False),bank(True))
        m=re.fullmatch(r"GTP_LUT([1-6])D?",kind)
        check(m and pin in ("Z","Z5") and int(width)==1<<int(m[1]),"unexpected LUT")
        n=5 if pin=="Z5" else int(m[1])
        return lut(table&((1<<(1<<n))-1),[ports[f"I{k}"] for k in range(n)])
    @lru_cache(maxsize=None)
    def get(name):
        if name=="1'b0": return LOW
        if name=="1'b1": return HIGH
        if not name: return X
        if feedback and name in signals:
            inputs.add(name)
            return signals[name]
        if name in q:
            typ,c,p=q[name]
            if c.startswith(("b2_s5","b2_mask")):
                check(p["CE"]=="fb_bwd_v_w" and p["CLK"]=="nt_clk","B2 input")
                inputs.add(p["D"])
                return signals[p["D"]]
            stages={"b2m":"b2_v","b3":"b2m_v","b3b":"b3_v","b3c":"b3b_v","b3d":"b3c_v"}
            stage=c.split("_")[0]
            if stage not in stages:
                other.add(name)
                return X
            check(p["CE"]==stages[stage] and p["CLK"]=="nt_clk" and typ in ("_SE","_RE"),"pipeline "+c)
            registers.add(c)
            return get(p["D"])
        if name not in driver:
            other.add(name)
            return X
        check(name not in active,"combinational dependence "+name)
        active.add(name)
        answer=logic(name)
        active.remove(name)
        return answer
    # Bits 15 and 14 of the 16-bit result share the same FF at this cut.
    check(feedback or "b3d_word[26], 1'b1, b3d_word[24], b3d_word[24], b3d_word[23]" in path,
          "disparity sign wiring changed")
    for key,want in expected.items():
        name="b3d_word[24]" if key=="b3d_word[25]" else key
        if feedback:
            kind,reg,p=q[name]
            check(kind=="_RE" and p["CE"]=="in_valid" and p["CLK"]=="nt_clk" and
                  p["R"]==r"\engine/vision/N375","feedback register "+name)
            registers.add(reg)
            name=p["D"]
        ones,zeros=get(name)
        wrong=(ones^want)|(zeros^(ALL^want))
        check(wrong==0,f"{key} test={(wrong & -wrong).bit_length()-1} mismatches={wrong.bit_count()}")
    check(not other,"external inputs in selected logic "+str(sorted(other)[:4]))
    check(len(inputs)==(1353 if feedback else 1056),"not every expected input reaches tested logic")
    return dict(tests=N,outputs=len(expected),cells=len(observed),registers=len(registers),
                coverage=coverage,inputs=len(inputs),free_inputs=len(other),compared_bits=N*len(expected))


def report(name,seal):
    if name.startswith("osr2_guard42_"):
        import stage_osr2_guard as stage
        from board19_osr2_guard_pins import home
    else:
        import stage_osr2 as stage
        from board19_osr2_pins import home
    project=stage.run_path(name)
    stage.verify(project)
    evidence=raw(home(project)/"qualification.json")
    record=json.loads(evidence)
    vm=project/VM
    bit=project/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    check(record["run"]==name and record["source"]==sha(raw(project/"assembly.json")) and
          record["sta"]["internal_pass"] and record["external_pass"] is None and
          record["sha"]==sha(raw(bit)) and vm.resolve(strict=True)==vm,
          "unverified OSR2 source")
    with vm.open("rb") as src, mmap.mmap(src.fileno(),0,access=mmap.ACCESS_READ) as net:
        digest=sha(net)
        check(digest==record["sta"]["hashes"][VM],"unverified netlist")
        path=netlist(net,"sgm_5path_wta_fused")
        forward,_=adapter(path,"f")
        reverse,_=adapter(path,"r")
        numbers=dict(fwd=evaluate(netlist(net,forward),True),
                     rev=evaluate(netlist(net,reverse),True),
                     choice=evaluate(attach(path,net)),mask=mask_cone(path))
        audit=dict(run=name,simulated=True,programmed=False,external_pass=None,netlist=digest,
                   qualification=sha(evidence),source=record["source"],bit_sha=record["sha"],
                   reader=sha(raw(Path(__file__))),parser=sha(raw(Path(__file__).with_name("board19_osr2_audit.py"))),
                   structure=structure(net),checks=numbers,full_chip_equivalence=False)
        check(digest==sha(net) and evidence==raw(home(project)/"qualification.json"),
              "changed inputs during review")
    folder=OUT/("board19_osr2_wta_"+name[5:])
    check(folder.resolve()==folder,"indirect evidence")
    data=json.dumps(audit,sort_keys=True,indent=2).encode("ascii")
    if seal:
        folder.mkdir()
        create(folder/"mapped.json",data)
    check(raw(folder/"mapped.json")==data,"changed structural evidence")
    print(json.dumps(dict(sha=sha(data),run=name,checks=numbers,external_pass=None)))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--seal",action="store_true")
    a=p.parse_args()
    report(a.run,a.seal)
