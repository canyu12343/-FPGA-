"""Headless OSC9 or diagnostic packet sequence probe. Never saves camera data.

A header-only capture cannot attest the frame CRC. For acceptance use
contest_station_v9 plus contest_audit_v9. No filling of missing blocks.
"""
import sys,time,ctypes as C,struct,socket,os,json,hashlib,datetime as dt
from pathlib import Path
from collections import Counter
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'software/host_pc'))
from contest_native_v9 import library,HEADER,BATCH,STRIDE
SOURCE="192.168.77.2"
META=struct.Struct(">4sIHH")
REC=struct.Struct("<dIH")
PROFILES={"osc9":(52010,b"OSC9"),"bench":(52012,b"L10T")}

def record(folder,seconds,mode):
    folder.mkdir()
    port,tag=PROFILES[mode]
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s,(folder/"trace.bin").open("xb") as out:
        lib=library()
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("",port))
        buf=C.create_string_buffer(BATCH*STRIDE)
        data=memoryview(buf).cast("B")
        handle=lib.osc9_open(s.fileno(),int.from_bytes(socket.inet_aton(SOURCE),"big"),port)
        if not handle:raise OSError("no receiver")
        start=time.perf_counter()
        at=dt.datetime.now().astimezone().isoformat()
        invalid=packets=0
        tick=start
        print("OPEN",folder,at,port,flush=True)
        try:
            while True:
                now=time.perf_counter()
                if now>=tick+5.:
                    print(round(now-start,2),packets,invalid,flush=True)
                    tick=now
                if now-start>=seconds:break
                count=lib.osc9_take(handle,buf,BATCH)
                if count<0:raise OSError("WinSock "+str(-count))
                for i in range(0,count*STRIDE,STRIDE):
                    ts,n,peer=HEADER.unpack_from(data,i)
                    if n!=1440 or not peer:
                        invalid+=1
                        continue
                    t,j,k,w=META.unpack_from(data,i+16)
                    if t!=tag or w!=1600 or k>=w:
                        invalid+=1
                        continue
                    out.write(REC.pack(ts,j,k))
                    packets+=1
        finally:peak=lib.osc9_close(handle)
    h=hashlib.sha256((folder/"trace.bin").read_bytes()).hexdigest()
    m=dict(profile=mode,started=at,source=SOURCE,port=port,begin=start,end=time.perf_counter(),
           packets=packets,invalid=invalid,peak=peak,crc_checked=False,content_sha=h)
    (folder/"info.json").write_text(json.dumps(m,indent=2))

def analyze(folder):
    info=json.loads((folder/"info.json").read_bytes())
    b=(folder/"trace.bin").read_bytes()
    if len(b)!=REC.size*info["packets"] or hashlib.sha256(b).hexdigest()!=info["content_sha"]:
        raise ValueError("bad capture")
    last=None
    codes=set()
    g=Counter()
    missing=Counter()
    rows=[]
    def flush():
        rows.append(dict(fid=frame,seen=len(codes),first=min(codes),last=max(codes),out_of_order=bad,
                         start=stamp,end=last,internal_miss=max(codes)-min(codes)+1-len(codes),
                         count_only=len(codes)==1600 and bad==0))
    for ts,j,k in REC.iter_unpack(b):
        if last is None or j!=frame:
            if last is not None:flush()
            frame=j
            codes.clear()
            old=-1
            stamp=ts
            bad=0
        if k<=old:bad+=1
        if k>old+1 and old>=0:
            g[k-old-1]+=1
            missing[k]+=1
        old=k
        codes.add(k)
        last=ts
    if last is not None:flush()
    summary=dict(stats=info,intervals=len(rows),complete_by_count=sum(r["count_only"] for r in rows),
                 out_of_order=sum(r["out_of_order"] for r in rows),gaps=g.most_common(12),where=missing.most_common(10),
                 missed_inside=sum(r["internal_miss"] for r in rows))
    with (folder/"packets.json").open("x") as f:json.dump(dict(summary,rows=rows),f)
    print(summary,rows[:2],rows[-1:],flush=True)
if __name__=="__main__":
    folder=Path(sys.argv[1]).resolve()
    if folder.parent.parent!=ROOT/"board_test_kit/results_v10" or not folder.parent.name.startswith("wired_"):
        raise ValueError("use a new wired results path")
    seconds=int(sys.argv[2])
    if not 1<=seconds<=180:raise ValueError("duration")
    record(folder,seconds,sys.argv[3])
    analyze(folder)
