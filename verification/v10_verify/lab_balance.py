"""Reconcile packet counts with the real MAC's outstanding final grant.

lab_observations deliberately reports a per-phase ideal (instant stop). Here
the cycle schedule includes the frame in flight across the phase boundary.
No camera frames are evaluated by this instrument.
"""
from lab_observations import PACES,PERIOD,ROOT,Path,sweep,records,need,sha,sys,json
from lab_wire import path,read,write,encode
from collections import Counter
def schedule(bit):
    # All start periods exceed the MAC busy interval. Acceptance is two
    # clocks after the phase latch. At acceptance MAC captures pos=0.
    # Its 1506th busy clock clears busy, visible one edge later.
    length=1<<bit
    last=0
    out=[]
    for i,pace in enumerate(PACES,1):
        first=max(i*length,last+1507)+2
        count=1+((i+1)*length-first)//pace
        last=first+(count-1)*pace
        out.append(dict(first=first-i*length,last=(i+1)*length-last,n=count,pace=pace))
    return out

def balance(folder,run,which):
    d=path(run)
    report=sweep(folder,which)
    fixture=[s.split() for s in read(d/"test.log").splitlines() if s.startswith("PK ")]
    for stage,v in enumerate(schedule(18),1):
        got=[int(r[2])-stage*(1<<18) for r in fixture if int(r[1])==stage]
        need(got==[v['first']+2+j*v['pace'] for j in range(v['n'])],"simulated cadence mismatch")
    plan=schedule(30)
    target=sum(v["n"] for v in plan)
    serial=report["serial"]
    armed=all(r['serial']==r['up'] for r in report['stages'])
    net=report["adapter"]
    packets=report["packets"]
    tx=report['launched']
    rx=packets['packets']
    loss=net['drop']
    held=[r for r in report['stages'] if not r['up']]
    need(serial['bad']==report['read_errors']==0 and net['gigabit'] and
         not(net['bad'] or packets['invalid']) and all(not r['duplicate'] and not r['reorder'] for r in report["stages"]),
         "unusable log")
    need(armed and tx==target or tx==0 and len(held)==6,"partially gated, attribution needs separate review")
    need(net['unicast']+net['multicast']==rx and rx+loss==tx,"NIC accounting")
    details=[]
    for schedule_row,r in zip(plan,report["stages"]):
        issued=schedule_row["n"] if armed else 0
        need(r['highest']<issued,"unexpected index")
        valid=r['unique']
        groups=r['complete_groups']
        possible=issued//1600
        details.append(dict(stage=r['stage'],mode=r["kind"],samples=r["serial"],link=r["up"],registers=r['states'],
                        sent=issued,received=valid,missing=issued-valid,complete=groups,groups=possible,
                        received_ratio=valid/issued if issued else None,
                        full_group_ratio=groups/possible if possible else None,
                        full_groups_per_s=groups/PERIOD,payload_mbps=valid*1440*8/PERIOD/1e6))
    need(sum(t["missing"] for t in details)==loss,"loss mismatch")
    need(sum(t["received"] for t in details if t["mode"]=="unicast")==net["unicast"],"wrong destination")
    result=dict(run=run,which=which,diagnostic_only=True,video=False,period_s=PERIOD,scheduled=target,
                launched=tx,datagrams=rx,discarded=loss,other_loss=tx-loss-rx,intervals=details,
                signals=serial,udp=packets["content_sha"],port=report["adapter_sha"],cycles=plan,
                image=sha(d/"prj_tasks/pnr_1/generate_bitstream/lab_board_v10.sbit"),test=sha(d/"test.log"),
                sources={n:sha(Path(__file__).with_name(n)) for n in ("lab_observations.py","lab_balance.py")})
    dst=folder/("balance_"+which+".json")
    raw=encode(json.dumps(result,indent=2,sort_keys=True))
    if not dst.exists():write(dst,raw)
    need(dst.read_bytes()==raw,"different report")
    print(which,"issued",tx,"host",rx,"discard",loss,"unaccounted",tx-rx-loss,sha(dst))
    print([(x['sent'],x["received"],x["complete"],x["groups"]) for x in details])
if __name__=="__main__":balance(Path(sys.argv[1]).resolve(),*sys.argv[2:])
