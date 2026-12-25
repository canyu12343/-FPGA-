"""Exercise the receiver and the OS UDP buffers over local loopback only."""
import sys, socket, time, threading, struct, json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from udp_cam_v8 import Frames
raw=Path(sys.argv[1]).read_bytes()
assert len(raw)==1350*960
pkts=[raw[i*1350+50:(i+1)*1350-4] for i in range(480)]
truth=b''.join(p[16:] for p in pkts)
rx=Frames()
frames=90
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
    sock.bind(('127.0.0.1',0))
    sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
    sock.settimeout(.6)
    target=sock.getsockname()
    def send():
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as src:
            start=time.perf_counter()
            for i in range(frames):
                for p in pkts:
                    src.sendto(p[:4]+struct.pack('>I',i)+p[8:],target)
                time.sleep(max(0,start+(i+1)/30-time.perf_counter()))
    thread=threading.Thread(target=send)
    thread.start()
    times=[]
    while True:
        try:
            data,addr=sock.recvfrom(1600)
        except socket.timeout:
            if not thread.is_alive():break
            continue
        frame=rx.push(data)
        if frame:
            times.append(time.perf_counter())
            assert frame[1]==truth
            if frame[0]==frames-1:break
    thread.join()
    fps=(len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0.
    print(json.dumps(dict(**rx.counts,fps=fps,source="CPU loopback, no PHY or display")))
    if len(times)!=frames or fps<29 or rx.counts['bad']:raise SystemExit(1)
