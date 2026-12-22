"""E99 sensor pin trial. Check raw E97, E98 support and all XYZ8 records."""
from portable_e99 import (HERE,project,check,verify,read,lf,sha,dump,HEADER,MANIFEST,
                           address,argparse,Path,support,xyz)
from portable_pins import (HARN,DRIVER,SOURCE,wrapper,watch,wire,EXPECTED,vectors,stimuli,
                          subprocess,struct,zlib,np)
import json

DVP=tuple(range(8))

def target(run):
    return project(run)/"pin_trial"


def measure_wait(data):
    # E97 happened not to hold a ticket in these scenes. Record the
    # longest wait independently of the sum; require less than one line.
    def insert(a,b):
        nonlocal data
        check(data.count(a)==1,"ticket instrumentation")
        data=data.replace(a,b)
    insert(b"unsigned current=0,after=0;",b"unsigned current=0,after=0,run_wait=0,peak_wait=0,waits=0;")
    insert(b"if(d.ticket)held++;",b"""if(d.ticket){
                held++;if(!run_wait)waits++;
                run_wait++;
                peak_wait=std::max(peak_wait,run_wait);
                need(run_wait<1828,"pair ticket held an entire line");
            }else run_wait=0;""")
    insert(b'std::fprintf(stderr,"POST ',b'''std::fprintf(stderr,"WAIT %u %u %u\\n",held,peak_wait,waits);
    std::fprintf(stderr,"POST ''')
    return data


def inputs(run,ip,mac):
    d=project(run)
    r,_,_=verify(run,ip,mac)
    src=d/"src"
    files={n:read(src/n) for n in r["files"] if n.endswith((".v",".vh",".hex")) and n!=SOURCE}
    files[HARN]=wrapper(read(src/SOURCE))
    files[DRIVER]=measure_wait(watch(lf(read(HERE/DRIVER))))
    check(len(files)==62 and files[HARN].count(b"contest_path_v9 engine(")==1,"pin path")
    meta=dict(board=sha(read(d/"assembly.json")),expected=EXPECTED,version=MANIFEST,
        verifier=sha(lf(read(Path(__file__)))),recipe=sha(lf(read(HERE/"build_cloud.ps1"))),
        verifier_base=sha(lf(read(HERE/"portable_pins.py"))),
        oracle=sha(lf(read(Path(support.__file__)))),xyz=sha(lf(read(Path(xyz.__file__)))),
        files={k:sha(v) for k,v in files.items()})
    return files,meta


def stage(run):
    files,meta=inputs(run,*address())
    d=target(run)
    (d/"src").mkdir(parents=True,exist_ok=False)
    for n,v in files.items():
        with (d/"src"/n).open("xb")as f:f.write(v)
    with (d/"trial.json").open("xb")as f:f.write(dump(meta))


def binary(run,ip,mac):
    d=target(run)
    files,meta=inputs(run,ip,mac)
    check(read(d/"trial.json")==dump(meta) and
          {f.name:read(f) for f in (d/"src").iterdir()}==files,"simulator source mismatch")
    pkg=d/"obj/check.exe"
    check(sha(read(pkg))==read(d/"signed.txt").decode("ascii").strip().lower(),"simulator mismatch")
    return pkg


def execute(name,index):
    ip,mac=address()
    program=binary(name,ip,mac)
    path=target(name)/str(index)
    check(not path.exists(),"new pin trial required")
    image=stimuli()
    row=vectors()["rows"][index]
    t,phase,seq,line=row["tv"]
    path.mkdir()
    with (path/"trace.txt").open("xb")as log,(path/"packets.bin").open("xb")as out:
        subprocess.run([program,str(t),"5",str(phase),str(seq),str(line)],input=image,
                     stdout=out,stderr=log,cwd=target(name),check=True,timeout=2800)
    print("PIN SIM",index,"finished")

def inspect(run,index,ip,mac):
    import socket
    _,camera,_=verify(run,ip,mac)
    d=target(run)/str(index)
    v=vectors()["rows"][index]
    lines=read(d/"trace.txt")
    events={}
    for raw in lines.decode("ascii").splitlines():
        k,*t=raw.split()
        check(k in ("FRAME","PAIR","TOTAL","SCREEN","POST","CLEAR","ABORT","WAIT"),"invalid trace")
        events.setdefault(k,[]).append(list(map(int,t)))
    # Packet queue occupancy and prefix length can change with transport
    # latency. Keep the camera checks, accepted frames and video CRCs exact.
    stats,=events["TOTAL"]
    (held,peak_wait,periods),=events["WAIT"]
    check(0<=peak_wait<1828 and 0<=periods<=5 and held==stats[7] and
          peak_wait<=held<=periods*peak_wait and (not periods)==(held==0),"line budget")
    check(len(stats)==15 and stats[0]==v["total"][0] and stats[4:7]==v["total"][4:7] and
          stats[8:]==v["total"][8:] and 0<stats[3]<32 and stats[2]==stats[1]*1494 and stats[1]<=v["total"][1],"queue bounds")
    check(events["SCREEN"]==v["display"] and
          events.get("CLEAR",[])==v["clear"] and events["POST"]==[v["post"]] and
          [item[0]for item in events["FRAME"]]==[item["seq"] for item in v["raw"]],"trace mismatch")
    # Decode the actual Ethernet bytes, including the incomplete prefix on cancellation.
    data=read(d/"packets.bin")
    n,count,length,peak,*_=stats
    check(len(data)==length==count*1494 and n==len(v["raw"]),"length")
    fault=v["tv"][2]
    prefix=count-1600*n
    check(0<=prefix<1600 and (not prefix or fault),"interrupted frame size")
    rx=xyz.TrialDecoder(camera.wire)
    rows=[]
    points=[]
    supported=[]
    ages=[]
    offset=0
    control=read(target(run)/"0"/"packets.bin") if prefix else None
    for seq in range(4,9):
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
            f=rx.push(payload,wire.SOURCE,42.+(seq+i/1600.)/30.)
            if damaged:
                start=((seq-4)*1600+i)*1494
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
                check(f["frame_id"]==old["seq"] and sha(original.tobytes())==old["raw"] and
                      f["generation"]==old["generation"] and f["certificate"]["tick"]==old["stamp"]
                      and c["alert_ms"]<=50.,"changed data or timing")
                rows.append(seq)
    counts={"complete":n}
    if fault:counts["incomplete" if prefix else "missing"]=1
    check(len(rows)==n and rx.counts==counts and offset==length,"decoder")
    return dict(index=index,accepted=rows,expected=EXPECTED,trace=sha(lines),frames=sha(data),
                total=count,prefix=prefix,peak=peak,counts=counts,physical=False,
                points=points,supported=supported,alert_ticks=ages,wait=held,longest=peak_wait,periods=periods)


def proof(run,ip,mac):
    exe=binary(run,ip,mac)
    return dict(model=sha(read(exe)),inputs=sha(read(target(run)/"trial.json")),expected=EXPECTED,
                source_files=60,tests=[inspect(run,k,ip,mac) for k in DVP],physical=False)


def certified(name,ip,mac):
    """Seeds may share pin tests only when ALL 63 files match modulo ROM paths."""
    origin=project(name)/"pin_reference.json"
    base=name
    if origin.exists():
        ref=json.loads(read(origin))
        base=ref["project"]
        check(base!=name and not target(name).exists() and
              read(origin)==dump(equivalent(name,base,ip,mac)),"incorrect pin reference")
    evidence=proof(base,ip,mac)
    check(read(target(base)/"summary.json")==dump(evidence),"evidence mismatch")
    return dict(evidence,origin=base)


def equivalent(name,base,ip,mac):
    check(name!=base and not (project(base)/"pin_reference.json").exists(),"no chained proof")
    a,_,_=verify(name,ip,mac)
    b,_,_=verify(base,ip,mac)
    s,t=project(name)/"src",project(base)/"src"
    check(a["profile"]==b["profile"] and
          {k for k in a["files"].keys()|b["files"].keys()
           if a["files"].get(k)!=b["files"].get(k)}=={HEADER},"design differs")
    head=read(s/HEADER)
    root=s.as_posix().encode()
    check(head.count(root)==2 and head.replace(root,t.as_posix().encode())==read(t/HEADER),"ROM paths")
    return dict(project=base,assembly=sha(read(project(name)/"assembly.json")),
                receipt=sha(read(target(base)/"summary.json")))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("cmd",choices=("stage","compiled","test","verify"))
    cli.add_argument("run")
    cli.add_argument("--reference")
    a=cli.parse_args()
    if a.reference:
        check(a.cmd=="verify" and not target(a.run).exists(),"invalid reference mode")
        ref=equivalent(a.run,a.reference,*address())
        certified(a.reference,*address())
        with (project(a.run)/"pin_reference.json").open("xb") as f:f.write(dump(ref))
        certified(a.run,*address())
        print("REFERENCE",a.run,a.reference)
        raise SystemExit(0)
    if a.cmd=="stage":stage(a.run)
    elif a.cmd=="compiled":print(binary(a.run,*address()).name)
    else:
        if a.cmd=="test":
            from concurrent.futures import ThreadPoolExecutor
            # Each process has a private trace directory. Verification runs
            # in original order only after all eight pin trials terminate.
            with ThreadPoolExecutor(max_workers=3) as pool:
                list(pool.map(lambda i:execute(a.run,i),DVP))
        if a.cmd=="verify":
            certified(a.run,*address())
            print("VERIFIED",a.run)
            raise SystemExit(0)
        r=proof(a.run,*address())
        if a.cmd=="test":
            with (target(a.run)/"summary.json").open("xb") as f:f.write(dump(r))
        check(read(target(a.run)/"summary.json")==dump(r),"evidence mismatch")
        print("VERIFIED",a.run,[(t["accepted"],t["total"],t["prefix"]) for t in r["tests"]])
