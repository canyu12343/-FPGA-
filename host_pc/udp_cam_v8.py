"""V8 isolated-link VGA receiver. Test patterns and live frames are disjoint."""
import argparse
import json
import socket
import struct
import time
from pathlib import Path

HEADER = struct.Struct(">4sIHHHH")
W, H, PORT = 640, 480, 52008
SOURCE = "192.168.77.2"


class Frames:
    def __init__(self, pattern=False):
        self.mode = 2 if pattern else 1
        self.fid = None
        self.rows = {}
        self.counts = dict(complete=0, bad=0, lost_rows=0, duplicates=0, old=0, skipped=0)
        self.invalid = False

    def push(self, packet):
        if len(packet) != HEADER.size+2*W:
            self.counts["bad"] += 1
            return
        magic, seq, y, h, w, kind = HEADER.unpack_from(packet)
        if (magic, h, w, kind) != (b"OSV8", H, W, self.mode) or y >= H:
            self.counts["bad"] += 1
            return
        if seq != self.fid:
            if self.fid is not None:
                delta = (seq-self.fid) & 0xffffffff
                if delta >= 0x80000000:
                    self.counts["old"] += 1
                    return
                self.counts["lost_rows"] += H-len(self.rows)
                self.counts["skipped"] += delta-1
            self.fid, self.rows, self.invalid = seq, {}, False
        data = packet[HEADER.size:]
        if y in self.rows:
            self.counts["duplicates"] += 1
            if self.rows[y] != data:
                self.invalid = True
                self.counts["bad"] += 1
            return
        if kind == 2 and data != PATTERN[y & 255]:
            self.invalid = True
            self.counts["bad"] += 1
            return
        self.rows[y] = data
        if len(self.rows) == H and not self.invalid:
            self.counts["complete"] += 1
            return seq, b"".join(self.rows[i] for i in range(H))


PATTERN = [bytes(v for x in range(W) for v in ((x+y)&255,255-((x+y)&255))) for y in range(256)]


def link_gate(counts, seconds, elapsed, fps, pattern):
    # A stopped source, short capture or stale preview must not pass on peak FPS.
    floor = .85 if pattern else 29.
    return (elapsed >= seconds and fps >= floor and counts["complete"] >= max(2,int(seconds*floor))
            and not any(counts[k] for k in ("bad","lost_rows","duplicates","old","skipped")))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pattern", action="store_true")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--save", type=Path, help="new directory for the first consecutive raw stereo burst")
    ap.add_argument("--burst", type=int, default=1, choices=(1,8))
    args = ap.parse_args()
    if args.pattern and args.save:
        ap.error("calibration captures require live mode")
    if args.preview or args.save:
        import numpy as np
        import site, sys
        sys.path.append(site.getusersitepackages())
        import cv2
    rx = Frames(args.pattern)
    t0 = last = time.monotonic()
    first = None
    displayed = False
    burst = []
    last_ui = 0.
    joining = True
    ignored_prefix = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8<<20)
        sock.bind(("", PORT))
        sock.settimeout(.05)
        while time.monotonic()-t0 < args.seconds:
            try:
                dat, peer = sock.recvfrom(2048)
                event = None
                if peer == (SOURCE,PORT):
                    # Only exclude the partial first frame if reception starts mid-scan.
                    if joining and len(dat)==HEADER.size+2*W:
                        magic,seq,y,h,w,mode = HEADER.unpack_from(dat)
                        if (magic,h,w,mode)==(b"OSV8",H,W,rx.mode) and 0<y<H and ignored_prefix in (None,seq):
                            ignored_prefix = seq
                            continue
                    joining = False
                    event = rx.push(dat)
            except socket.timeout:
                event = None
            now = time.monotonic()
            if event:
                seq, data = event
                first = now if first is None else first
                last = now
                if args.save and len(burst)<args.burst:
                    if burst and ((seq-burst[-1][0])&0xffffffff)!=1:
                        burst.clear()
                    burst.append((seq,data))
                if args.preview:
                    eyes = np.frombuffer(data, dtype=np.uint8).reshape(H,W,2)
                    img = np.hstack((eyes[:,:,0], eyes[:,:,1]))
                    cv2.putText(img, ("TEST" if args.pattern else "RAW VGA")+f"  #{seq}",
                                (10,25), cv2.FONT_HERSHEY_SIMPLEX,.65,255,2)
                    cv2.imshow("OSV8",img)
                    displayed = True
            # 14,400 rows/s at VGA30. Pump GUI once per frame or timeout,
            # never once per datagram (a 1 ms wait would drop most rows).
            if args.preview and (event or now-last_ui >= .05):
                last_ui = now
                if displayed and now-last > (.65 if not args.pattern else 1.5):
                    cv2.destroyAllWindows()
                    displayed = False
                if cv2.waitKey(1) & 255 == 27:
                    break
    elapsed = time.monotonic()-t0
    if args.preview:
        cv2.destroyAllWindows()
    if args.save and len(burst)==args.burst:
        args.save.mkdir(parents=True,exist_ok=False)
        for seq,data in burst:
            eyes=np.frombuffer(data,dtype=np.uint8).reshape(H,W,2)
            for i,eye in enumerate("LR"):
                if not cv2.imwrite(str(args.save / f"{seq}_{eye}.png"), eyes[:,:,i]):
                    raise OSError("save failed")
        (args.save/"frames.json").write_text(json.dumps([k for k,_ in burst]))
    fps = (rx.counts["complete"]-1)/(last-first) if first and first<last else 0
    ok = link_gate(rx.counts,args.seconds,elapsed,fps,args.pattern) and (
        args.save is None or len(burst)==args.burst)
    stats = dict(**rx.counts, fps=round(fps,3), mode=rx.mode, accepted=ok,
                 ignored_initial_id=ignored_prefix,partial_rows=len(rx.rows)%H, seconds=elapsed)
    if args.save and len(burst)==args.burst:
        (args.save/"link.json").write_text(json.dumps(stats),encoding="utf8")
    print(json.dumps(stats))
    return int(not ok)


if __name__ == "__main__":
    raise SystemExit(main())
