"""CPU-only replay of RTL-generated OSV9 datagrams. No socket, board, physical link or sleep."""
from pathlib import Path
import hashlib,json,sys,time,statistics
from datetime import datetime
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
import workstation_depth_v9 as app
from check_depth_wire import packets,HEAD,SOURCE

def digest(f):return hashlib.sha256(f.read_bytes()).hexdigest()

def run():
    source=ROOT/".sim_out/v9/depth_20261220_130023_940/3_3100_0/frames.wire"
    proof=ROOT/"verification/board_test_kit/results_v9/depth_proof_20261220_130826_941533.json"
    test=next(v for v in json.loads(proof.read_text())["tests"] if v["mode"]==0)
    assert digest(source)==test["wire_sha256"]
    wire=list(packets(source.read_bytes()))
    assert len(wire)==3600
    rx=app.Rx(app.Profile())
    result=[]
    for i in range(33):
        # Re-number only metadata before timing. Payload and its CRC stay intact.
        idx=i%3
        frame=[p[:4]+(i+1).to_bytes(4,"big")+p[8:] for p in wire[idx*1200:(idx+1)*1200]]
        start=time.perf_counter()
        for p in frame:rx.ingest(p,SOURCE,time.perf_counter())
        decode=time.perf_counter()-start
        g,frames,fps,counts=rx.read(time.perf_counter())
        assert counts==dict(complete=i+1) and g==0 and frames and frames[-1]["frame_id"]==i+1,(i,g,counts,decode)
        assert hashlib.sha256(frames[-1]["raw"]).hexdigest()==test["core"][idx]["sha256"]
        start=time.perf_counter()
        img=app.render(rx.dec.profile,frames,0.,counts,False,"memory benchmark")
        visual=time.perf_counter()-start
        if i>=3:result.append((decode*1000,visual*1000))
    stats={}
    for label,x in zip(("decode_ms","render_ms","combined_ms"),(*zip(*result),[sum(z) for z in result])):
        stats[label]=dict(p50=statistics.median(x),p95=sorted(x)[28],peak=max(x),mean=statistics.mean(x))
    out=dict(samples=result,stats=stats,measured="in-memory decode and offscreen drawing, no I/O or vsync",
        hashes={p.relative_to(ROOT).as_posix():digest(p) for p in (source,proof,Path(__file__),
          ROOT/"software/host_pc/workstation_depth_v9.py",ROOT/"software/host_pc/udp_depth_v9.py",
          ROOT/"software/host_pc/workstation_osv8_v9.py",ROOT/"verification/v9_verify/check_depth_wire.py")})
    p=ROOT/"verification/board_test_kit/results_v9"/("throughput_depth_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with p.open("x") as f:json.dump(out,f,indent=2)
    print(p)
    print(json.dumps(stats))
if __name__=="__main__":run()
