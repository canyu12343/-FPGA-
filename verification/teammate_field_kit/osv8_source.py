"""Receive real OSV8 stereo bursts. Test datagrams are never capture input."""
import socket
import sys
import time
from pathlib import Path
import numpy as np

# The host and field kit deliberately share the same row validator.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "software/host_pc"))
from udp_cam_v8 import Frames, SOURCE, PORT, HEADER, W, H


def receive_burst(sock,n,timeout,swap=False):
    rx=Frames(pattern=False)
    frames=[]
    deadline=time.monotonic()+timeout
    started=False
    while time.monotonic()<deadline and len(frames)<n:
        try:
            data,addr=sock.recvfrom(2048)
        except socket.timeout:
            continue
        if addr!=(SOURCE,PORT):continue
        if len(data)!=HEADER.size+2*W:
            raise ValueError("bad_packet_length")
        magic,seq,y,height,width,kind=HEADER.unpack_from(data)
        if (magic,height,width,kind)!=(b"OSV8",H,W,1) or y>=H:
            raise ValueError("wrong_protocol_or_pattern")
        if not started and y!=0:continue
        started=True
        result=rx.push(data)
        if any(rx.counts[k] for k in ("lost_rows","duplicates","bad","skipped","old")):
            raise ValueError("incomplete_burst:"+str(rx.counts))
        if result:
            fid,buf=result
            pair=np.frombuffer(buf,dtype=np.uint8).reshape(H,W,2)
            frames.append(dict(frame_id=fid,width=W,height=H,flags=None,cam1_ok=None,cam2_ok=None,
                               ae_locked=None,flip_hw=None,skew_ms=None,cam1=pair[:,:,int(swap)].copy(),
                               cam2=pair[:,:,1-int(swap)].copy(),source="osv8",rows=H))
    if len(frames)!=n:raise ValueError(f"timeout: {len(frames)}/{n}")
    return frames


def grab(n,seconds,swap):
    # Reopening the socket discards old frames while the user changes pose.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
        sock.bind(("",PORT))
        sock.settimeout(.15)
        return receive_burst(sock,n,seconds,swap)

