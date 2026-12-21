"""Account for an isolated six-step sweep, without treating test traffic as video.

Serial QPC timestamps bound whole read() chunks. Per-phase adapter samples are
the interior of the phase only. Use a silent margin at both ends for totals.
The CRC field is inspected for every byte of the actual diagnostic session.
"""
from lab_serial import ROOT,Path,need,harvest,sha,sys,json,crc8,struct,Counter
import bisect,csv,re,math
PERIOD=(1<<30)/125e6
PACES=[125000,12500,4167,2604,2604,125000]
REC=struct.Struct("<dIH")
LABELS=("rx","unicast","multicast","drop","bad")
def records(d):
    b=(d/"trace.bin").read_bytes()
    # The port can contain the previous program's A5 38 frames during JTAG.
    # No resynchronization once the first A5 4B with counter zero has passed.
    i=0
    while True:
        i=b.find(b"\xa5K\0\0",i)
        need(i>=0 and i+30<=len(b),"missing FPGA startup")
        if crc8(b[i:i+29])==b[i+29]:break
        i+=1
    start=i
    stop=len(b)
    while i+30<=stop and b[i:i+2]==b"\xa5K":
        need(crc8(b[i:i+29])==b[i+29],"CRC failure during FPGA run")
        i+=30
    rows,bad=harvest(b[start:i])
    need(not bad and len(rows)>6050 and rows[-1]["stage"]>=7 and
         not any(x['seq']!=k or x['overflow'] for k,x in enumerate(rows)) and
         all(x['sent']<=y['sent'] for x,y in zip(rows,rows[1:])),"incomplete diagnostic trace")
    need(i+30>stop or (rows[-1]["stage"]==8 and not harvest(b[i:])[0]),"unexpected UART interruption")
    times=list(csv.DictReader((d/"times.csv").open()))
    end=[int(x["end_offset"]) for x in times]
    need(end==sorted(end) and end[-1]==len(b),"offset mismatch")
    for r in rows:
        r["qpc"]=float(times[bisect.bisect_left(end,start+(r["seq"]+1)*30)]["QPC"])
    need({r["stage"] for r in rows}>={0,1,2,3,4,5,6,7},"missing stage")
    return rows,dict(prefix=start,prior_crc_candidates=harvest(b[:start])[1],tail=len(b)-i,checked=len(rows),bad=bad,
                     sha=sha(d/"trace.bin"),times=sha(d/"times.csv"))

def sweep(directory,name):
    need(re.fullmatch(r"lab\d+",name) and directory.parent==ROOT/"board_test_kit/results_v10" and
         directory.name.startswith("wired_"),"invalid run scope")
    rows,serial=records(directory/("mdio_"+name))
    path=directory/("trace_"+name)
    trace=(path/"trace.bin").read_bytes()
    info=json.loads((path/"info.json").read_bytes())
    need(info["profile"]=="bench" and len(trace)==REC.size*info["packets"] and
         sha(path/"trace.bin")==info["content_sha"],"wrong trace")
    f=directory/("port_"+name+".jsonl")
    port=[json.loads(a) for a in f.read_text().splitlines()]
    need(port[-1].get("complete") and not port[0]["tx_enabled"] and not any(p["sent"] for p in port[1:]),"unexpected stimulus")
    port=[p for p in port if "qpc" in p]
    epoch=next(r["qpc"] for r in rows if r["stage"]==1 and r["stable"])
    need(port[0]["qpc"]<epoch-1 and port[-1]["qpc"]>epoch+PERIOD*6+.25 and
         info["begin"]<epoch-1 and info["end"]>epoch+PERIOD*6+.25,"insufficient window")
    def section(left,right):
        points=[p for p in port if left<=p['qpc']<=right]
        need(len(points)>=2,"port sample missing")
        a,b=points[0],points[-1]
        return dict(seconds=b["qpc"]-a["qpc"],gigabit=all(p["speed"]==1000000000 for p in points),
                    **{k:(b[k]-a[k])&0xffffffff for k in LABELS})
    stages=[]
    for stage,period in enumerate(PACES,1):
        n=(2**30-2)//period+1
        sel=[x for x in rows if x["stable"] and x["stage"]==stage]
        need(845<len(sel)<870,"unexpected duration")
        counts=Counter((x["mode"],x["gbsr"],x["confirm"]) for x in sel)
        states=[(f"{m:04x}/{g:04x}/{b:04x}",z) for (m,g,b),z in counts.most_common(5)]
        left=epoch+(stage-1)*PERIOD
        net=section(left+.28,left+PERIOD-.28)
        stages.append(dict(stage=stage,kind="unicast" if stage<=4 else "broadcast",
                           rate=125e6/period,limit=n,serial=len(sel),up=sum(x["link"] for x in sel),
                           falls=sel[-1]["drops"],sent0=sel[0]["sent"],sent1=sel[-1]["sent"],
                           states=states,interior=net,arrivals=0,duplicate=0,reorder=0,highest=-1,seen=bytearray(n)))
    for ts,j,k in REC.iter_unpack(trace):
        s=j>>24
        need(1<=s<=6 and k<1600,"bad UDP interval")
        r=stages[s-1]
        idx=(j&0xffffff)*1600+k
        if idx>=r["limit"]:raise ValueError("sequence exceeds physical sweep")
        r['arrivals']+=1
        r['duplicate']+=int(r['seen'][idx]>0)
        r['reorder']+=int(idx<r['highest'])
        r['seen'][idx]=1
        r['highest']=max(r['highest'],idx)
    nominal=sum(r['limit'] for r in stages)
    total=rows[-1]["sent"]
    for r in stages:
        arr=r.pop("seen")
        r['unique']=sum(arr)
        r['absent_from_nominal']=len(arr)-sum(arr)
        r['complete_groups']=sum(all(arr[i:i+1600]) for i in range(0,len(arr)-1599,1600))
        r['possible_groups']=len(arr)//1600
    full=section(epoch-1,epoch+6*PERIOD+1)
    return dict(sweep=name,serial=serial,packets=info,stage_seconds=PERIOD,nominal=nominal,
                launched=total,missed_before_host=nominal-total,adapter=full,adapter_sha=sha(f),
                read_errors=rows[-1]['read_errors'],address=rows[-1]['addr'],stages=stages,
                diagnostic_only=True)

def run(base,name):
    s=sweep(base,name)
    print("diagnostic only",s['launched'],s['nominal'],s['adapter'],s['read_errors'],s["serial"]["bad"])
    for r in s["stages"]:
        print(r["stage"],r["kind"],r["up"],r["states"][:1],r["unique"],r["limit"],"complete",
              r["complete_groups"],r["possible_groups"],"interior drops",r["interior"]["drop"])
    file=base/("sweep_"+name+".json")
    raw=json.dumps(s,sort_keys=True,indent=2).encode()
    if file.exists():need(raw==file.read_bytes(),"changed evidence")
    else:
        with file.open("xb") as out:out.write(raw)
    print(sha(file))
if __name__=="__main__":run(Path(sys.argv[1]).resolve(),sys.argv[2])
