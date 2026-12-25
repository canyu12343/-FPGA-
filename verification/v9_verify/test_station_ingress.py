"""VGA30 OSC9 software integration gate. One RTL frame repeated with generated IDs and timestamps.
Only loopback UDP. Test peer translation is not linked into the live workstation. No sensor timing claim.
"""
import hashlib,json,socket,struct,subprocess,sys,threading,time
from datetime import datetime
from pathlib import Path
from test_depth_loopback import PortAdapter,LOOP
from check_contest_stream import load,SMOKE,SIM,packets,ROOT
from report_io import sha
WIRE=SIM/SMOKE/"1_310_0/frames.wire"
N=301


def send(port):
    parts=list(packets(WIRE.read_bytes()))
    assert len(parts)==1600
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((LOOP,0))
        sock.connect((LOOP,port))
        print(sock.getsockname()[1],flush=True)
        if sys.stdin.readline().strip()!="go":raise RuntimeError("barrier")
        start=time.perf_counter()
        for seq in range(N):
            n=(seq+1).to_bytes(4,"big")
            for j in range(0,1600,40):
                t=start+(seq+j/1600.)/30.-time.perf_counter()
                if t>0:time.sleep(t)
                for k in range(j,j+40):
                    p=parts[k]
                    if k==1599:p=p[:32]+struct.pack(">Q",69723+900000*seq)+p[40:]
                    assert sock.send(p[:4]+n+p[8:])==1440
        print(time.perf_counter()-start)


def check(native=False,buffered=False):
    from contest_view_v9 import Dashboard
    from contest_record_v9 import Receiver,Profile,Session,SOURCE
    sources=[Path(__file__).resolve(),Path(__file__).with_name("test_depth_loopback.py").resolve(),WIRE,
             *[ROOT/"software/host_pc"/(k+".py") for k in ("contest_station_v9","contest_view_v9","contest_record_v9",
             "contest_geometry_v9","contest_locator_v9","contest_latency_v9","contest_epipolar_v9","udp_contest_v9",
             "workstation_depth_v9","udp_depth_v9","status_osc9_v9","serial_win32")]]
    def manifest():return {p.relative_to(ROOT).as_posix():sha(p) for p in sources}
    cpp=Path(__file__).resolve().with_name("station_source_v9.cpp")
    if native:sources.append(cpp)
    if buffered:
        from contest_native_v9 import BufferedReceiver,CPP,names
        sources.extend([ROOT/"software/host_pc/contest_native_v9.py",CPP,*names()])
    before=manifest()
    f=load()
    out=SIM/("osc9_software_only_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    out.mkdir()
    print(out,flush=True)
    sess=Session(out,Profile(),None)
    app=Dashboard(None)
    app.uv=(375,242)
    app.draw(f,simulation=True)
    rx=(BufferedReceiver if buffered else Receiver)(Profile())
    if native:
        subprocess.run(["D:/computer/mingw64/bin/g++.exe","-std=c++17","-O2","-static",str(cpp),"-lws2_32",
                        "-o",str(out/"loopback.exe")],check=True)
    stop=threading.Event()
    seen=0
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((LOOP,0))
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.settimeout(.04)
        cmd=[sys.executable,"-X","utf8","-s","-B","-u",str(Path(__file__).resolve()),str(sock.getsockname()[1])]
        if native:cmd=[str(out/"loopback.exe"),str(sock.getsockname()[1]),str(WIRE)]
        with subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,
                              creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0)) as proc:
            port=proc.stdout.readline().strip()
            if not port:raise ValueError(proc.stderr.read())
            if buffered:
                source=rx
                worker=threading.Thread(target=rx._run,args=(sock,stop,(LOOP,int(port))),daemon=True)
            else:
                source=PortAdapter(sock,int(port),SOURCE)
                worker=threading.Thread(target=rx.run,args=(source,stop),daemon=True)
            worker.start()
            try:
                proc.stdin.write("go\n")
                proc.stdin.flush()
                close=time.perf_counter()+22
                while time.perf_counter()<close:
                    _,items,fps,c=rx.read(time.perf_counter())
                    hw=sess.collect(rx)
                    if rx.failure:
                        print("receive error",rx.failure,flush=True)
                        break
                    if items and seen!=items[-1]["frame_id"]:
                        a=items[-1]
                        seen=a["frame_id"]
                        if a["raw"]!=f["raw"]:raise ValueError("payload differs")
                        if seen%75==0:app.choose(app.index+1)
                        app.draw(a,hw,fps,simulation=True)
                        sess.shown(a)
                    if seen==N:break
                    time.sleep(.001)
                elapsed=float(proc.stdout.readline().strip())
                assert proc.wait(timeout=3)==0
            finally:
                stop.set()
                worker.join(1)
        report=sess.finish(rx,time.perf_counter(),rx.failure)
    assert before==manifest()
    good=bool(source.seen==N*1600 and report["frames"]==N and report["passed_transport"]
              and all(r["crc32"]==f["crc32"] and r["frame_id"]==i+1 for i,r in enumerate(sess.rows)))
    proof=dict(software_test_only=True,producer="native" if native else "python",one_simulated_raster=True,synthesized_ids_and_ticks=True,
        monitor_verified=False,physical_network_verified=False,frames_requested=N,packets_received=source.seen,
        offscreen_submissions=sess.rendered,source_seconds=elapsed,run=str(out.relative_to(ROOT).as_posix()),
        source_hashes=before,report=report,summary_sha256=sha(out/"summary.json"),passed=good)
    file=ROOT/"verification/board_test_kit/results_v9"/(out.name+".json")
    file.write_text(json.dumps(proof,indent=2),encoding="utf-8")
    print("PASS" if good else "FAIL",file.name,source.seen,report["frames"],sess.rendered,report["issues"])
    if not good:raise SystemExit(1)


if __name__=="__main__":
    if sys.argv[1:]==["--buffered"]:check(True,True)
    elif sys.argv[1:]==["--native"]:check(True)
    elif len(sys.argv)==2:send(int(sys.argv[1]))
    else:check()
