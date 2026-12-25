"""Same-rig E97 sensor pin qualification without an old workstation or board."""
from portable_e97 import (ROOT,HERE,FOLDER,project,check,verify,read,lf,sha,table,dump,
                          MAC,HEADER,MANIFEST,address,argparse,subprocess,re,os,Path,json,zlib,struct)
from resync_build import watch,wrapper,HARN,DRIVER
import metric_wire_fixture_v10 as fixture
import udp_contest_v9 as wire
import numpy as np

EXPECTED="c7e2ca0c0d3f85dcd10a2ea78077b9634117ec052c155f04ca6e33a538f08a2a"
DVP=(0,5)
SOURCE="contest_board_v9.v"

def vectors():
    raw=lf(read(FOLDER/"expected.json"))
    check(sha(raw)==EXPECTED,"expected data changed")
    base=json.loads(raw)
    check(base["synthetic"] and not base["physical"] and len(base["rows"])==8,"vectors")
    return base


def target(run):
    return project(run)/"pin_trial"


def inputs(run,ip,mac):
    d=project(run)
    r,_,_=verify(run,ip,mac)
    src=d/"src"
    files={n:read(src/n) for n in r["files"] if n.endswith((".v",".vh",".hex")) and n!=SOURCE}
    files[HARN]=wrapper(read(src/SOURCE))
    files[DRIVER]=watch(lf(read(HERE/DRIVER)))
    check(len(files)==60 and files[HARN].count(b"contest_path_v9 engine(")==1,"pin path")
    meta=dict(board=sha(read(d/"assembly.json")),expected=EXPECTED,version=MANIFEST,
        verifier=sha(lf(read(Path(__file__)))),recipe=sha(lf(read(HERE/"build_same_camera.ps1"))),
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


def stimuli():
    v=vectors()
    spec,_=table()
    cam=json.loads(read(ROOT/"verification"/spec["sensor"]))
    raw=np.stack([fixture.canvas(cam,s) for s in v["scenes"]])
    check(raw.shape==(5,480,640,2) and raw.dtype==np.uint8 and
          all(r["source"]==sha(raw.tobytes()) for r in v["rows"]),"fixture changed")
    return raw.tobytes()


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
        check(k in ("FRAME","PAIR","TOTAL","SCREEN","POST","CLEAR","ABORT"),"invalid trace")
        events.setdefault(k,[]).append(list(map(int,t)))
    check(events["SCREEN"]==v["display"] and events["TOTAL"]==[v["total"]] and
          events.get("CLEAR",[])==v["clear"] and events["POST"]==[v["post"]] and
          [item[0]for item in events["FRAME"]]==[item["seq"] for item in v["raw"]],"trace mismatch")
    # Decode the actual Ethernet bytes, including the incomplete prefix on cancellation.
    data=read(d/"packets.bin")
    n,count,length,*_=v["total"]
    check(len(data)==length==count*1494 and n==len(v["raw"]),"length")
    fault=v["tv"][2]
    prefix=count-1600*n
    check(0<=prefix<1600 and (not prefix or fault),"interrupted frame size")
    rx=wire.Decoder(camera.wire)
    rows=[]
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
                check(f["frame_id"]==old["seq"] and sha(f["raw"])==old["raw"] and
                      f["generation"]==old["generation"] and f["certificate"]["tick"]==old["stamp"]
                      and c["alert_ms"]<=50.,"changed data or timing")
                rows.append(seq)
    counts={"complete":n}
    if fault:counts["incomplete" if prefix else "missing"]=1
    check(len(rows)==n and rx.counts==counts and offset==length,"decoder")
    return dict(index=index,accepted=rows,expected=EXPECTED,trace=sha(lines),frames=sha(data),
                total=count,prefix=prefix,counts=counts,physical=False)


def proof(run,ip,mac):
    exe=binary(run,ip,mac)
    return dict(model=sha(read(exe)),inputs=sha(read(target(run)/"trial.json")),expected=EXPECTED,
                source_files=58,tests=[inspect(run,k,ip,mac) for k in DVP],physical=False)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("cmd",choices=("stage","compiled","test","verify"))
    cli.add_argument("run")
    a=cli.parse_args()
    if a.cmd=="stage":stage(a.run)
    elif a.cmd=="compiled":print(binary(a.run,*address()).name)
    else:
        if a.cmd=="test":
            for k in DVP:execute(a.run,k)
        r=proof(a.run,*address())
        if a.cmd=="test":
            with (target(a.run)/"summary.json").open("xb") as f:f.write(dump(r))
        check(read(target(a.run)/"summary.json")==dump(r),"evidence mismatch")
        print("VERIFIED",a.run,[(t["accepted"],t["total"],t["prefix"]) for t in r["tests"]])
