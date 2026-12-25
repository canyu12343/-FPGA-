"""Test-only UDP load fixture. Bind *both* endpoints to ephemeral loopback ports.
The FPGA application is never launched and its peer validation is not changed.
Only the source socket address delivered by this test adapter is translated.
"""
import argparse,collections,hashlib,json,os,socket,statistics,subprocess,sys,threading,time
from pathlib import Path
from datetime import datetime
ROOT=Path(__file__).resolve().parents[2]
SOURCE_FILE=ROOT/".sim_out/v9/depth_20261220_130023_940/3_3100_0/frames.wire"
OUT=ROOT/"verification/board_test_kit/results_v9"
PROOF=OUT/"depth_proof_20261220_130826_941533.json"
LOOP="127.0.0.1"
N=1200
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def checked():
    case=next(c for c in json.loads(PROOF.read_bytes())["tests"] if c["mode"]==0)
    if digest(SOURCE_FILE)!=case["wire_sha256"]:raise ValueError("fixture source")
    return case
def send(dest,count,frequency):
    checked()
    blob=SOURCE_FILE.read_bytes()
    assert len(blob)==1366*N*3
    payload=[blob[p+50:p+1362] for p in range(0,len(blob),1366)]
    assert all(len(p)==1312 and p[:4]==b"OSV9" for p in payload)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((LOOP,0))
        sock.connect((LOOP,dest))
        print(sock.getsockname()[1],flush=True)
        if sys.stdin.readline().strip()!="ready":return 2
        clock=time.perf_counter
        first=clock()
        firsts=[]
        total=0
        for f in range(count):
            n=(f+1).to_bytes(4,"big")
            pos=f%3*N
            for i in range(0,N,40):
                deadline=first+(f+i/N)/frequency
                wait=deadline-clock()
                if wait>0:time.sleep(wait)
                if i==0:firsts.append(clock()-first)
                for a in payload[pos+i:pos+i+40]:
                    # Change only the synthetic sequence. End-to-end payload CRC unchanged.
                    if sock.send(a[:4]+n+a[8:])!=1312:raise RuntimeError("send")
                    total+=1
        print(json.dumps(dict(generated=total,elapsed=clock()-first,starts=firsts)),flush=True)
    return 0

class PortAdapter:
    def __init__(self,sock,port,peer):
        self.sock,self.real,self.peer=sock,(LOOP,port),peer
        self.seen=0
    def recvfrom(self,n):
        body,who=self.sock.recvfrom(n)
        if who!=self.real:raise ValueError("unexpected sender on loopback")
        self.seen+=1
        return body,self.peer

def evaluate(count,frequency):
    sys.path.insert(0,str(ROOT/"software/host_pc"))
    import workstation_depth_v9 as app
    case=checked()
    app.cv2.setNumThreads(1)
    rx=app.Rx(app.Profile())
    clock=time.perf_counter
    halt=threading.Event()
    arrivals=[];seen=set();draw=[]
    reference=[v["sha256"] for v in case["core"]]
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((LOOP,0))
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.settimeout(.09)
        capacity=sock.getsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF)
        child=[sys.executable,"-s","-B","-u",str(Path(__file__).resolve()),"--send",str(sock.getsockname()[1]),
               "--count",str(count),"--frequency",str(frequency)]
        with subprocess.Popen(child,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                               text=True,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0)) as proc:
            port=proc.stdout.readline().strip()
            if not port:raise RuntimeError(proc.stderr.read())
            s=PortAdapter(sock,int(port),app.SOURCE)
            reader=threading.Thread(target=rx.run,args=(s,halt),daemon=True)
            reader.start()
            try:
                proc.stdin.write("ready\n");proc.stdin.flush()
                deadline=clock()+count/frequency+3
                drained_at=None
                while clock()<deadline:
                    gen,frames,fps,counts=rx.read(clock())
                    if rx.failure:raise ValueError(rx.failure)
                    for f in frames:
                        i=f["frame_id"]
                        if i in seen:continue
                        seen.add(i)
                        if hashlib.sha256(f["raw"]).hexdigest()!=reference[(i-1)%3]:
                            raise ValueError("content mismatch")
                        arrivals.append([i,f["seconds"]])
                    if frames and (not draw or frames[-1]["frame_id"]!=draw[-1][0]):
                        before=clock()
                        image=app.render(rx.dec.profile,frames,fps,counts,False,"loopback test")
                        draw.append([frames[-1]["frame_id"],(clock()-before)*1e3])
                    if proc.poll() is not None:
                        if drained_at is None:drained_at=clock()
                        if len(seen)==count or clock()-drained_at>.19:break
                    time.sleep(.001)
                if proc.poll() is None:raise TimeoutError("sender deadline")
                if proc.returncode:raise RuntimeError(proc.stderr.read())
                tx=json.loads(proc.stdout.read())
                stats=dict(rx.dec.counts)
            finally:
                halt.set()
                if proc.poll() is None:proc.terminate()
                reader.join(1)
    arrival=(len(arrivals)-1)/(arrivals[-1][1]-arrivals[0][1]) if len(arrivals)>1 else 0
    produced=(count-1)/(tx["starts"][-1]-tx["starts"][0])
    ok=(s.seen==tx["generated"]==N*count and stats=={"complete":count} and
        [n for n,_ in arrivals]==list(range(1,count+1)) and produced>=frequency*.98 and not rx.failure)
    paths=[SOURCE_FILE,PROOF,Path(__file__),ROOT/"software/host_pc/workstation_depth_v9.py",
           ROOT/"software/host_pc/udp_depth_v9.py",ROOT/"software/host_pc/workstation_osv8_v9.py"]
    record=dict(mode="test-only ephemeral loopback, fixed peer adapter; no NIC or FPGA",
        passed=ok,count=count,frequency=frequency,sent=tx,recv_packets=s.seen,socket_capacity=capacity,
        counters=stats,arrivals=arrivals,offscreen_draw=draw,arrival_fps=arrival,source_fps=produced,
        sources={p.relative_to(ROOT).as_posix():digest(p) for p in paths})
    name=OUT/("loopback_depth_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with name.open("x",encoding="utf-8") as f:json.dump(record,f,indent=2)
    print(name)
    print("PASS" if ok else "NOT PASSED",s.seen,stats,len(draw),produced,arrival)
    return int(not ok)
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--send",type=int)
    p.add_argument("--count",type=int,choices=range(10,181),default=60)
    p.add_argument("--frequency",type=int,choices=(15,25,30,60),default=30)
    a=p.parse_args()
    sys.exit(evaluate(a.count,a.frequency) if a.send is None else send(a.send,a.count,a.frequency))

