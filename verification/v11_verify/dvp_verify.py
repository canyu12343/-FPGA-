"""Independent verification from RGB565 through active video and OSC9 to both-eye geometry."""
from dvp_run import (vectors,sha,require,get,WORK,Path,re,np,signature,screen_profile,SCENES,TV,store)
from bus_verify import COUNT,LENGTH,mi,wire,parse,region_oracle
from geometry_v11 import measure,table_native
from geometry_v10 import box_native_v10 as bnative
import argparse,time,cv2,zlib,struct
import display_oracle,display_predict


def quantized(gray):
    rgb=gray.astype(np.uint32)
    Rgb=((rgb>>3)<<11)|((rgb>>2)<<5)|(rgb>>3)
    r=(Rgb>>11)&31
    g=(Rgb>>5)&63
    b=Rgb&31
    return (((r*8+(r>>2))+2*(g*4+(g>>4))+(b*8+(b>>2)))//4).astype("u1")


def logs(folder):
    require(re.fullmatch(r"dvp_stream_\d{8}_\d{6}_\d{6}",folder),"run name")
    root=WORK/folder
    require(root.resolve()==root,"link")
    info=get(root/"input.json")
    result=get(root/"outcome.json")
    log=root/"trace.txt"
    data=root/"ethernet.bin"
    require(not result["code"] and result["log"]==sha(log) and result["output"]==sha(data),"simulator exit")
    _,_,fmt,grid,raw,pin=vectors(info["key"],info["setting"])
    require(pin==info and info["synthetic"] and not info["physical"],"inputs changed")
    return root,fmt,grid,raw,info,log.read_text("ascii").splitlines(),data.read_bytes()


def check(folder,compute=True):
    root,fmt,grid,raw,info,log,data=logs(folder)
    skew,_,fault,row_bad=TV[info["setting"]]
    def lines(kind):
        return [list(map(int,line.split()[1:])) for line in log if line.startswith(kind+" ")]
    require(len(log)==sum(len(lines(k)) for k in ("PAIR","FRAME","SCREEN","ABORT","POST","TOTAL")),"unexpected log entry")
    expected=[i+4 for i in range(len(SCENES)) if i+4!=fault]
    n=len(expected)
    (total,)=lines("TOTAL")
    done,packets,size,peak,l,r,depth_peak,held,ok,lost,published,skipped,seen,aborts,drops=total
    partial=packets-n*COUNT
    require(done==ok==published==n and not skipped and 0<=partial<COUNT and
            size==len(data)==packets*1494 and lost==3+int(bool(fault)),
            "counts")
    post=lines("POST")
    require(post==([[1,1,12,9,2]] if fault else [[0,0,0,1,0]]) and drops==int(bool(fault)),
            "unexplained telemetry")
    if fault:
        (canceled,)=lines("ABORT")
        require(canceled[1]==640*row_bad and canceled[2]//192==partial and canceled[3]==0,
                "wrong valid prefix length")
    else:require(not partial,"unexpected prefix")
    require(0<peak<=32 and 0<l<=16 and 0<r<=16 and 0<depth_peak<=32768,"physical buffers")
    require([v[0] for v in lines("ABORT")]==([fault] if fault else []) and aborts==int(bool(fault)),
            "corrupt frame did not cancel")
    pairs=lines("PAIR")
    require(len(pairs)>=max(expected)+1 and all(a[0]==a[1]==a[2]==j+1 for j,a in enumerate(pairs)),
            "sensor frame order")
    for j,a in enumerate(pairs):
        _,_,_,lt,rt,dt,line1,line2,lock=a
        require(lt-rt==dt and abs(dt+skew)<=2 and line1 in (1828,1829) and line2 in (1828,1829)
                and bool(lock)==(j>=3),"camera alignment")
        if j:require(lt-pairs[j-1][3] in (899516,899517,899518),"nominal cadence")
    require([r[0] for r in lines("FRAME")]==expected,"wrong releases")
    if compute:
        require(table_native.attach() and bnative.attach(),"missing native kernels")
    checked=[]
    rx=mi.MetricDecoder(fmt.wire,grid,signature(grid))
    cursor=0
    prefix=None
    for i,(seq,when,led,h,regions,count,bad,alarms) in enumerate(lines("FRAME")):
        if fault and seq==fault+1 and partial:
            # Exercise the real receiver on the incomplete prefix before
            # advancing to the next pair. No discarded data may be published.
            chunk=data[cursor:cursor+partial*1494]
            cursor+=len(chunk)
            crc=0
            for j in range(partial):
                packet=chunk[j*1494:(j+1)*1494]
                body=packet[50:-4]
                require(packet[:8]==b"\x55"*7+b"\xd5" and
                    zlib.crc32(packet[8:-4])==int.from_bytes(packet[-4:],"little"),"partial FCS")
                require(wire.HEAD.unpack_from(body)[1:3]==(fault,j) and
                        struct.unpack_from(">HHH",packet,42)==(52010,52010,1448),"partial order")
                require(rx.push(body,wire.SOURCE,100+(fault+j/COUNT)/30.) is None,
                        "premature publication")
                crc=zlib.crc32(body[wire.HEADER:],crc)
            require(rx.current==fault and rx.remaining==COUNT-partial and rx.terminal is None,
                    "prefix should have no certificate")
            prefix=dict(seq=fault,blocks=partial,crc=crc)
        p=data[cursor:cursor+LENGTH]
        cursor+=LENGTH
        q=parse(p,mi.MetricDecoder(fmt.wire,grid,signature(grid)))
        for j in range(COUNT):
            body=p[1494*j+50:1494*(j+1)-4]
            f=rx.push(body,wire.SOURCE,100+(seq+j/COUNT)/30.)
            require((f is not None)==(j+1==COUNT),"OSC9 completeness")
        require(f["frame_id"]==seq and count==i+1 and q["raw"]==f["raw"],"decode disagreement")
        verify=fmt.check(f)
        original=quantized(raw[seq-4])
        require(np.array_equal(original[...,0],f["raw_left"]) and
                np.array_equal(original[...,1],f["raw_right"]),"DVP RGB565")
        c=f["certificate"]
        start=pairs[seq-1]
        require(c["tick"]==start[3] and c["dt_cyc"]==start[5] and
                 [c["line_l"],c["line_r"]]==start[6:8] and c["commit_ticks"]==when-start[3],"timestamp")
        require(led==(1,2,4,6)[c["global_alert"]] and 0<c["alert_ticks"]<=1350000,"lamps")
        after=bool(fault and seq>fault)
        require(bad==3+int(after) and alarms==(9 if after else 1),"sticky flags")
        labels,stats,support=screen_profile.candidates(fmt,f["disp_q"],f["conf"])
        topo=region_oracle.topology(labels)
        # The counter is pre-filter. The checksum covers the qualified,
        # area-ranked records only. Preserve the two different populations.
        require(topo["crc"]==h and stats["components"]==regions and
                topo["hits"]==(1<<min(4,stats["admissible"]))-1,"regions")
        display=display_oracle.reference(f)
        solution={}
        if compute:
            cv2.setRNGSeed(472)
            np.random.seed(472)
            solution=measure.solve(f,fmt,"live_model")
            require(solution["frame"]==measure.identity(f) and "error" not in solution,"host geometry")
        row=dict(seq=seq,tick=when,generation=f["generation"],alert_ms=c["alert_ms"],loc_ms=c["location_ms"],
                 region_counts=stats,admitted=topo,origin=sha(root/"input.json"),render=display,proposal=verify["proposal"],led=led,
                 raw_sha=signature(f["raw"]),wire_sha=signature(p),diagnostics=[bad,alarms],geometry=solution)
        print("CHECK",seq,display,led,round(c["alert_ms"],3),solution.get("reason"),
              (solution.get("box") or {}).get("dims"),flush=True)
        checked.append(row)
    expect={"complete":n}
    if fault:expect["incomplete" if partial else "missing"]=1
    require(cursor==len(data) and rx.validated==n and rx.counts==expect and
            all(row["generation"]-checked[0]["generation"]==int(bool(fault and row["seq"]>fault))
                for row in checked),"sequence gaps")
    order=[]
    displays=lines("SCREEN")
    require(len(displays)==seen,"video ledger")
    for i,(s,digest,pub) in enumerate(displays):
        if i:require(s==displays[i-1][0]+1,"unexpected scan gap")
        if not order or order[-1]!=digest:order.append(digest)
        require(pub in (len(order),len(order)+1),"crossing display generation")
    require(order==[row["render"] for row in checked],"HDMI frame/caption mismatch")
    print("VERIFIED",folder,total,rx.counts)
    return dict(inputs=sha(root/"input.json"),outcome=sha(root/"outcome.json"),total=total,
             dec=dict(rx.counts),post=post[0],prefix=prefix,pairs=pairs,display=displays,frames=checked,physical=False,
             geometry=compute,code={p.name:sha(p) for p in (Path(__file__),Path(display_oracle.__file__),
                Path(display_predict.__file__),Path(measure.__file__),table_native.MODULE,bnative.MODULE)})


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("folder")
    a=p.parse_args()
    record=check(a.folder)
    print("SEALED",store(WORK/a.folder/"verified.json",record,True))
