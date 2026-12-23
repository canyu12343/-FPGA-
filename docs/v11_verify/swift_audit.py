"""Verify all DVP exposures, every MAC byte, and unbroken 720p video at 42.02 Hz input."""
from swift_pins import (target,project,address,verify,binary,DVP,read,sha,check,dump,vectors,Path,
                        RATE,INTERVAL,LINE,EXPECTED)
from cloud_pins import wire,xyz,support,np,struct,zlib
from itertools import groupby
import argparse
import swift_acquire as sync


def unique(seq):
    return [key for key,_ in groupby(row[1] for row in seq)]


def inspect(run,index,ip,mac):
    import socket
    _,camera,_=verify(run,ip,mac)
    delta=sync.OFFSET if index==sync.CASE else 0
    d=sync.home(run) if delta else target(run)/str(index)
    v=vectors()["rows"][index]
    lines=read(d/"trace.txt")
    events={}
    for raw in lines.decode("ascii").splitlines():
        k,*t=raw.split()
        allowed=("FRAME","PAIR","TOTAL","SCREEN","POST","CLEAR","ABORT","WAIT","SLOT")
        check(k in allowed or delta and k in ("VTS","APPLY","ACK"),"invalid trace")
        events.setdefault(k,[]).append(list(map(int,t)))
    stats,=events["TOTAL"]
    slots,=events["SLOT"]
    (held,peak_wait,periods),=events["WAIT"]
    check(0<=peak_wait<7830 and 0<=periods<=5 and held==stats[7] and
          peak_wait<=held<=periods*peak_wait and (not periods)==(held==0),"late ticket")
    expected=v["total"][8:12]
    expected[1]+=delta  # extra pairs deliberately withheld during sensor correction
    check(len(stats)==15 and stats[0]==v["total"][0] and stats[8:12]==expected and
          stats[13:]==v["total"][13:] and 0<stats[3]<32 and
          max(stats[4:6])<16 and 0<stats[6]<32768 and stats[2]==stats[1]*1494,
          "queue bounds or frame acceptance")
    check(len(slots)==4 and 1506<=slots[0]<=slots[1] and slots[2]+slots[3]==stats[1]-1,"IFG")
    pairs={v[0]:v for v in events["PAIR"]}
    check(len(pairs)==len(events["PAIR"]) and all(j in pairs for j in range(1,9+delta)),"missing capture")
    sync_proof=None
    if delta:
        executable=sync.binary(run,ip,mac)
        # First preserve the open-loop negative test. This fixture has no
        # SCCB return path, so it must stop before publishing any data.
        prior=target(run)/str(index)
        refusal=read(prior/"trace.txt")
        check(b"ERROR 8192 1 1 1" in refusal and b"transport or camera state" in refusal and
              not read(prior/"packets.bin") and b"FRAME " not in refusal,"expected VTS refusal missing")
        check(events["VTS"]==[[1,1,985],[2,1,984]] and
              events["APPLY"]==[[2,985,1896],[3,984,0]] and
              events["ACK"]==[[2,1,0],[3,2,0]],"servo acknowledgement order")
        check(all(pairs[j][8]==0 for j in range(1,4+delta)) and
              all(abs(pairs[j][5]-(473 if j<3 else 473-LINE/2))<2 for j in range(1,9+delta)),
              "unexpected lock or skew response")
        check(all(abs(pairs[j+1][4]-pairs[j][4]-INTERVAL-(LINE/2 if j==2 else 0))<1
                  for j in range(1,8+delta)),"wrong right sensor period")
        sync_proof=dict(request=events["VTS"],apply=events["APPLY"],ack=events["ACK"],
                  pre=pairs[1][5],post=pairs[4+delta][5],first=4+delta,offset=delta,
                  model=sha(read(executable)),manifest=sha(read(d/"trial.json")),refusal=sha(refusal),
                  modeled_sccb=True)
    clocks=[pairs[j+1][3]-pairs[j][3] for j in range(1,8+delta)]
    check(all(abs(t-INTERVAL)<1 for t in clocks),"incorrect physical frame interval")
    for j in range(1,9+delta):
        row=pairs[j]
        check(row[:3]==[j]*3 and row[3]-row[4]==row[5] and
              all(abs(t-LINE)<1 for t in row[6:8]) and (j<4+delta or row[8]==1),"sensor intervals or lock")
    delays=[row[1]-pairs[row[0]][3] for row in events["FRAME"]]
    check(all(0<v<=INTERVAL+7830 for v in delays),"commit deadline")
    # Display scans repeat at another cadence. Compare the entire sequence
    # of distinct raster CRCs against the 30-Hz reference, including HUD.
    show=unique(events["SCREEN"])
    check(show==unique(v["display"]) and len(show)==stats[0] and
          len(events["SCREEN"])==stats[12] and
          all(b[0]==a[0]+1 for a,b in zip(events["SCREEN"],events["SCREEN"][1:])) and
          events.get("CLEAR",[])==v["clear"] and events["POST"]==[v["post"]] and
          [item[0] for item in events["FRAME"]]==[item["seq"]+delta for item in v["raw"]],"trace mismatch")
    # Decode the actual Ethernet bytes, including the incomplete prefix on cancellation.
    data=read(d/"packets.bin")
    n,count,length,peak,*_=stats
    check(len(data)==length==count*1494 and n==len(v["raw"]),"length")
    fault=v["tv"][2]+delta
    prefix=count-1600*n
    check(0<=prefix<1600 and (not prefix or fault),"interrupted frame size")
    rx=xyz.TrialDecoder(camera.wire)
    rows=[]
    points=[]
    supported=[]
    ages=[]
    offset=0
    control=read(target(run)/"0"/"packets.bin") if prefix else None
    for seq in range(4+delta,9+delta):
        damaged=seq==fault
        for i in range(prefix if damaged else 1600):
            buf=data[offset:offset+1494]
            offset+=1494
            check(buf[:8]==b"\x55"*7+b"\xd5" and buf[8:14]==mac and buf[14:22]==bytes.fromhex(
                  "024f535600020800") and buf[38:42]==socket.inet_aton(ip) and
                  buf[34:38]==socket.inet_aton(wire.SOURCE[0]) and
                  struct.unpack_from(">HHHH",buf,42)==(52010,52010,1448,0),"wrong destination")
            total=sum(struct.unpack_from(">10H",buf,22))
            while total>65535:total=(total&65535)+(total>>16)
            check(total==65535 and zlib.crc32(buf[8:-4])==int.from_bytes(buf[-4:],"little"),"IP or FCS")
            payload=buf[50:-4]
            check(wire.HEAD.unpack_from(payload)[1:3]==(seq,i),"packet order")
            f=rx.push(payload,wire.SOURCE,42.+(seq+i/1600.)/float(RATE))
            if damaged:
                start=((seq-4-delta)*1600+i)*1494
                check(payload[wire.HEADER:]==control[start+50+wire.HEADER:start+1490],"different prefix")
            check((f is not None)==(i==1599),"partial publication")
            if f is not None:
                old=v["raw"][len(rows)]
                c=camera.check(f)
                # Undo only the E98 bit in the received OSC9 words. Reject
                # even one changed byte in any other lane, including invalid Q6.
                original=np.frombuffer(f["raw"],wire.DTYPE).copy()
                original["conf"]=support.original(original["disp_q"],original["conf"])
                points.append(c["points"])
                supported.append(c["support"])
                ages.append(int(f["certificate"]["alert_ticks"]))
                check(f["frame_id"]==old["seq"]+delta and sha(original.tobytes())==old["raw"] and
                      f["generation"]==old["generation"] and f["certificate"]["tick"]==pairs[seq][3]
                      and c["alert_ms"]<=50.,"changed data or timing")
                rows.append(seq)
    counts={"complete":n}
    if fault:counts["incomplete" if prefix else "missing"]=1
    check(len(rows)==n and rx.counts==counts and offset==length,"decoder")
    # Preserve wire IDs. The longer warm-up is never counted as completed frames.
    return dict(index=index,accepted=rows,servo=sync_proof,expected=EXPECTED,trace=sha(lines),frames=sha(data),
                total=count,prefix=prefix,peak=peak,counts=counts,physical=False,
                points=points,supported=supported,alert_ticks=ages,wait=held,longest=peak_wait,periods=periods,scan_crcs=show,
                slots=slots,paired=clocks,commit_cycles=delays,queue=stats[3:7])


def proof(run,ip,mac):
    exe=binary(run,ip,mac)
    return dict(model=sha(read(exe)),inputs=sha(read(target(run)/"trial.json")),expected=EXPECTED,
                source_files=60,parser=sha(read(Path(__file__))),tests=[inspect(run,k,ip,mac) for k in DVP],physical=False)



def certified(run,ip,mac):
    r=proof(run,ip,mac)
    check(read(target(run)/"summary.json")==dump(r),"unverified pin trial")
    return r


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("run")
    cli.add_argument("--index",type=int,choices=DVP)
    cli.add_argument("--seal",action="store_true")
    a=cli.parse_args()
    if a.index is not None:
        check(not a.seal,"cannot seal a single trial")
        binary(a.run,*address())
        row=inspect(a.run,a.index,*address())
        print(row)
    elif a.seal:
        r=proof(a.run,*address())
        with (target(a.run)/"summary.json").open("xb") as f:f.write(dump(r))
        print("SEALED",a.run,len(r["tests"]),sha(dump(r)))
    else:
        print("VERIFIED",a.run,len(certified(a.run,*address())["tests"]))
