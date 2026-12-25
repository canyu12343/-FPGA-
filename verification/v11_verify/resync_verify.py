"""Check E97 pin traces. Use every successful E96 RGB565 byte as a differential reference."""
import re,zlib,struct,argparse
from resync_run import WORK,vectors,boundary,sha,require,TV,SCENES,store,get,Path,np,signature
from preview_gate import TRACES as CONTROL
from dvp_verify import quantized,display_oracle,mi,parse,wire,region_oracle,COUNT,LENGTH
from geometry_v11 import measure,table_native
from geometry_v10 import box_native_v10 as native
import cv2


def pins(folder):
    require(re.fullmatch(r"recovery_stream_\d{8}_\d{6}_\d{6}",folder),"trial")
    d=WORK/folder
    for name in ("input.json","outcome.json","ethernet.bin","trace.txt"):
        path=d/name
        require(path.resolve()==path and path.is_file(),"trial path")
    a,b=get(d/"input.json"),get(d/"outcome.json")
    require(b["code"]==0 and b["output"]==sha(d/"ethernet.bin") and
        b["log"]==sha(d/"trace.txt"),"incomplete simulation")
    _,_,geom,grid,raw,want=vectors(a["key"],a["setting"])
    require(want==a and a["synthetic"] and not a["physical"],"stimulus")
    known,digest=CONTROL[0]
    old=WORK/known
    require(sha(old/"verified.json")==digest,"control proof")
    proof=get(old/"verified.json")
    require(proof["inputs"]==sha(old/"input.json") and a["sha"]==get(old/"input.json")["sha"] and
        proof["outcome"]==sha(old/"outcome.json") and get(old/"outcome.json")["output"]==sha(old/"ethernet.bin"),
        "mismatched sensor or control")
    return d,geom,grid,raw,a,old,proof


def check(folder):
    root,geom,grid,raw,a,ctrl,proof=pins(folder)
    dt,_,fault,row=TV[a["setting"]]
    messages=(root/"trace.txt").read_text("ascii").splitlines()
    event={}
    for text in messages:
        tag,*values=text.split()
        require(tag in ("PAIR","FRAME","SCREEN","ABORT","CLEAR","POST","TOTAL"),"unexpected message")
        event.setdefault(tag,[]).append(list(map(int,values)))
    damaged=bool(fault)
    occupied=int(damaged and row>0)
    expected=[j+4 for j in range(len(SCENES)) if j+4!=fault]
    require([r[0] for r in event["FRAME"]]==expected,"lost good frame")
    n=len(expected)
    (total,)=event["TOTAL"]
    done,packets,size,peak,l,r,depth_peak,held,ok,lost,published,skipped,seen,aborts,drops=total
    require(done==ok==published==n and lost==3+int(damaged) and drops==occupied and not skipped and
            aborts==int(damaged) and 0<peak<=32 and 0<l<=16 and 0<r<=16 and 0<depth_peak<=32768,
            "pipeline counters")
    require(event["POST"]==[[int(damaged),occupied,4*occupied,9 if damaged else 1,2 if damaged else 0]],
            "watchdog or transport fault")
    clear=event.get("CLEAR",[])
    partial=packets-n*COUNT
    require(size==1494*packets==(root/"ethernet.bin").stat().st_size and 0<=partial<COUNT,"Ethernet length")
    if damaged:
        (aborted,)=event["ABORT"]
        require(aborted[:2]==[fault,row*640] and aborted[2]//192==partial and aborted[3]==0 and
                clear==[[row,2 if occupied else 1,occupied,4*occupied]],"abort with wrong ownership or latency")
    else:require(not clear and not partial and "ABORT" not in event,"unexpected cancel")
    times=event["PAIR"]
    require(len(times)>max(expected),"truncated sensor")
    for i,(seq,left,right,lt,rt,skew,al,ar,lock) in enumerate(times):
        require(seq==left==right==i+1 and lt-rt==skew and abs(skew+dt)<=2 and
            al in (1828,1829) and ar in (1828,1829) and lock==int(i>=3),"wrong frame pairing")
        if i:require(lt-times[i-1][3] in (899516,899517,899518),"sensor cadence")
    reference=(ctrl/"ethernet.bin").read_bytes()
    def baseline(seq,j):
        p=(seq-4)*LENGTH+j*1494
        return reference[p+50+wire.HEADER:p+1490]
    videos=event["SCREEN"]
    require(len(videos)==seen,"display counter")
    order=[]
    for i,(s,crc,js) in enumerate(videos):
        if i:require(s==videos[i-1][0]+1,"scan gap")
        if not order or order[-1]!=crc:order.append(crc)
        require(js in (len(order),len(order)+1),"video and publication order")
    require(table_native.attach() and native.attach(),"native geometry")
    rx=mi.MetricDecoder(geom.wire,grid,signature(grid))
    pixels=(root/"ethernet.bin").read_bytes()
    offset=0
    rows=[]
    post=[]
    for seq in range(4,4+len(SCENES)):
        count=partial if seq==fault else COUNT
        packet=pixels[offset:offset+count*1494]
        offset+=len(packet)
        f=None
        for j in range(count):
            part=packet[1494*j:1494*(j+1)]
            body=part[50:-4]
            require(part[:8]==b"\x55"*7+b"\xd5" and zlib.crc32(part[8:-4])==int.from_bytes(part[-4:],"little")
                and struct.unpack_from(">HHH",part,42)==(52010,52010,1448)
                and wire.HEAD.unpack_from(body)[1:3]==(seq,j),"FCS or packet order")
            require(body[wire.HEADER:]==baseline(seq,j),"raw, corrected, Q6 or confidence changed")
            f=rx.push(body,wire.SOURCE,100+(seq+j/COUNT)/30.)
            require((f is not None)==(j==COUNT-1),"partial submission")
        if seq==fault:
            require(not count or (rx.current==seq and rx.terminal is None and rx.remaining==COUNT-count),
                    "unexpected terminal")
            continue
        independent=parse(packet,mi.MetricDecoder(geom.wire,grid,signature(grid)))
        require(f["frame_id"]==seq and independent["raw"]==f["raw"],"receiver drift")
        old=proof["frames"][seq-4]
        ref=quantized(raw[seq-4])
        require(np.array_equal(ref[...,0],f["raw_left"]) and np.array_equal(ref[...,1],f["raw_right"]) and
                signature(f["raw"])==old["raw_sha"],"wrong physical RGB565 raster")
        match=geom.check(f)
        c=f["certificate"]
        phase=times[seq-1]
        i=len(rows)
        frame,commit,led,h,ncomp,accepted,bad,diag=event["FRAME"][i]
        earlier=int(damaged and seq>fault)
        require(frame==seq and accepted==i+1 and bad==3+earlier and diag==(9 if earlier else 1) and
            c["tick"]==phase[3] and c["dt_cyc"]==phase[5] and phase[6:8]==[c["line_l"],c["line_r"]] and
            commit==phase[3]+c["commit_ticks"] and 0<c["alert_ticks"]<=1350000 and
            led==old["led"]==(1,2,4,6)[c["global_alert"]],"wrong diagnostic")
        labels,stats,_=boundary.candidates(geom,f["disp_q"],f["conf"])
        require(region_oracle.topology(labels)["crc"]==h and stats["components"]==ncomp and
                match["proposal"]==old["proposal"],"CCL")
        raster=display_oracle.reference(f)
        require(raster==old["render"],"display changed")
        cv2.setRNGSeed(472)
        np.random.seed(472)
        solution=measure.solve(f,geom,"live_model")
        require("error" not in solution and solution["frame"]==measure.identity(f)
                and solution.get("box")==old["geometry"].get("box") and not solution["accuracy_verified"],
                "different solver output")
        rows.append(dict(seq=seq,stamp=c["tick"],raw=old["raw_sha"],wire=signature(packet),render=raster,
            loc_ms=c["location_ms"],alert_ms=c["alert_ms"],generation=f["generation"],fit=solution))
        post.append(f["generation"]-earlier)
    exp={"complete":n}
    if damaged:exp["incomplete" if partial else "missing"]=1
    require(len(set(post))==1 and rx.counts==exp and rx.validated==n and offset==size and
            [v["render"] for v in rows]==order,"display or decoder continuity")
    print("VERIFIED",folder,TV[a["setting"]],n,partial,clear,rx.counts)
    return dict(inputs=sha(root/"input.json"),outcome=sha(root/"outcome.json"),control=CONTROL[0],
                trial=a["setting"],frames=rows,physical=False,display=videos,total=total,post=event["POST"][0],
                decoded=dict(rx.counts),clear=clear,versions={p.name:sha(p) for p in (Path(__file__),
                Path(display_oracle.__file__),Path(measure.__file__),Path(__file__).with_name("dvp_verify.py"),
                table_native.MODULE,native.MODULE)})


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("folder")
    x=cli.parse_args()
    print("SEALED",store(WORK/x.folder/"verified.json",check(x.folder),True))
