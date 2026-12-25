"""Read-only diagnostics for Arch 5. Run from any directory using Python -B."""
import sys, time, socket, binascii, json
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "verification/sim_python"), str(ROOT / "software/host_pc")]
import contest_benchmark as bench
import calib_and_lut as lut
import udp_loopback_sim as udp
from workstation_3d import FrameReceiver
from command_center_server import CommandCenterState

def optics():
    for z, dims, yaw in [(500,(65,42,30),27),(1000,(130,85,60),34),
                         (2000,(260,170,120),22),(3000,(380,250,180),41)]:
        _,_,d,off,*_ = bench.render_physical_stereo_box(z,dims,yaw)
        roi=d[6:-6,38:-6]
        print(f"Z={z}, offset={off}, GT range={d.min():.3f}..{d.max():.3f}, ROI GT>127: {(roi>127).mean():.3%}")
    y,x=np.mgrid[:720,:1280]
    xx,yy=lut.lut_grid_to_pixel_coords_q4(lut.generate_compressed_lut(x,y),1280,720)
    print("Identity LUT max abs x,y px:",abs(xx/16-x).max(),abs(yy/16-y).max(),"at (1278,718):",xx[718,1278]/16,yy[718,1278]/16)
    w=1280
    for d in [64,96,128]:
        bits=w*(3*d*7+8+3*7+2*(15*d+8)+2*(10*d+8))
        print("SGM d, bits, ideal DRM36K, saving if omit wide output:", d,bits,bits/36864,2*w*(10*d+8)/36864)
    # Compare exact normalized/clipped SGM state with the existing step.
    rng=np.random.default_rng(421)
    a=rng.integers(0,108,(20000,128),dtype=np.int16)
    p=rng.integers(12,45,(len(a),1))
    def neighbor(v):
        u=np.pad(v,((0,0),(1,1)),constant_values=511)
        return np.minimum(v,8+np.minimum(u[:,:-2],u[:,2:]))
    m=a.min(axis=1,keepdims=True)
    exact=np.minimum(neighbor(a),m+p)-m
    shrunk=np.minimum(neighbor(np.minimum(a-m,44)),p)
    print("Clipped state mismatches over",a.size,"lanes:",np.count_nonzero(exact!=shrunk))

def receiver():
    rx=FrameReceiver("127.0.0.1",0,8,2)
    rx.start()
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as tx:
            for typ,size in [(udp.MSG_LEFT_RECT,8),(udp.MSG_DEPTH_Q4,16)]:
                for _ in range(2):
                    tx.sendto(udp.encode_packet(typ,7,0,bytes([1])*size),("127.0.0.1",rx.port))
            time.sleep(.25)
            with rx.lock:
                print("Only duplicate row 0 of 2: packets, completed, missing depth row invalid:",
                      rx.rx_packets,rx.completed_frames,None if rx.latest_disp_q4 is None else (rx.latest_disp_q4[1]==65535).all())
    finally:
        rx.stop()
    a=bytes(range(256))*5
    for f,n in [(udp.crc16_ccitt_false,120),(lambda b:binascii.crc_hqx(b,65535),10000)]:
        assert f(a)==udp.crc16_ccitt_false(a) and f(b"123456789")==0x29B1
        t=time.perf_counter()
        for _ in range(n): f(a)
        print(f"{f.__name__}: {n*len(a)/1e6/(time.perf_counter()-t):.2f} MB/s (1280 B payload only)")

def profile():
    state=CommandCenterState()
    for w,h in [(320,240),(640,480),(1280,720)]:
        left,q,fx,fy,cx,cy,bl,_=udp.make_synthetic_depth_frame(w,h)
        if w*2>1462:
            try:
                state._analyze_frame(left,q,fx,fy,cx,cy,bl,None,"synthetic profile","fpga_udp",0)
            except AssertionError as exc:
                print(f"{w}x{h}: {exc}")
                continue
        samples=[]
        for i in range(6):
            t=time.perf_counter()
            out=state._analyze_frame(left,q,fx,fy,cx,cy,bl,None,"synthetic profile","fpga_udp",i)["payload_base"]
            t1=time.perf_counter()
            out["depth_png_b64"]=state.render_depth_png_b64(q,"TURBO")
            sz=len(json.dumps(out).encode())
            samples.append([(t1-t)*1000,(time.perf_counter()-t)*1000])
        print(f"{w}x{h}, median of 5 after warm-up: analyze ms, incl PNG+JSON ms",
              np.median(samples[1:],axis=0).round(2),"bytes",sz,"measurement",out["meas"] is not None)

if __name__=="__main__":
    optics()
    receiver()
    profile()

