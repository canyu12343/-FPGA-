"""Ledger and thread checks, no real port, clocks or metric profile are opened."""
import time,threading,struct,sys,contextlib,io
from test_latency_uart import stimuli
from test_depth_queue import ROOT
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_latency_v9 import (Witness,Ledger,REPORT,marker,crc,sample_id,request,CLOCK,U64)
from contest_station_v9 import parse

def telemetry(i,led=0x88):
    return REPORT.pack(b"\xa5\x39",led,0,i&0xffffffff,350,0,4,0)

def response(msg,tick):
    out=b"\xa5\x3b"+msg[2:14]+struct.pack("<Q",tick&U64)
    return out+struct.pack("<H",crc(out))

def data(i=47,t=2**64-180000,now=7.):
    f=dict(frame_id=i,generation=4,calib_id=22,cfg_epoch=8,crc32=5355,seconds=now,
           certificate=dict(tick=t,dt_cyc=350,commit_ticks=905000))
    r=dict(found=True,frame_key=sample_id(f),xyz_mm=[72.,20.,1010.],last_packet_to_result_ms=5.)
    return f,r

def ledgers():
    assert marker(0xffffffff,0x4a2e5a00,0xfff30001)==stimuli()[0]
    f,r=data()
    assert request(dict(f,calib_id=0),r) is None and request(f,dict(r,found=False)) is None
    try:request(dict(f,frame_id=5),r)
    except ValueError:pass
    else:raise AssertionError("wrong coordinate")
    item=request(f,r)
    a=Ledger()
    assert not a.issue(item,7.01)
    assert not list(a.receive(telemetry(46)+telemetry(47,8),7.02))
    assert not a.issue(item,7.03)
    assert not list(a.receive(telemetry(47)+telemetry(48),7.04))
    msg=a.issue(item,7.05)
    assert msg
    packet=response(msg,item["tick"]+1200000)
    bad=packet[:-1]+bytes([packet[-1]^1])
    unknown=response(marker(42,7,item["tick"]),item["tick"]+1200000)
    events=[]
    for b in b"\x00\xa5\x32"+bad+unknown+packet+packet:
        events.extend(a.receive(bytes([b]),7.06))
    assert len(events)==1 and a.counts["crc"]==1 and a.counts["unmatched"]==2
    event=events[0]
    assert abs(event["upper_ms"]-1200350*1000/CLOCK)<1e-9 and event["end_to_end_ms"] is None
    assert event["upper_ms"]>event["earlier_vsync_to_commit_ms"]
    msg=a.issue(item,7.07)
    assert not list(a.receive(response(msg,item["tick"]+5),7.08)) and a.counts["impossible"]==1
    assert a.issue(item,7.10)
    a.expire(7.31)
    assert a.counts["expired"]==1 and not a.pending and not a.issue(item,7.31)
    print("PASS CRC, receipt identity, frame age, both clocks, 64-bit wrap, latency bounds and transport failures")

class Dummy:
    def __init__(self):
        self.next=telemetry(46)+telemetry(47)
        self.sent=0
        self.closed=False
    def read(self):
        time.sleep(.001)
        msg,self.next=self.next,b""
        return msg
    def write(self,msg):
        self.sent+=1
        self.next=response(msg,4800000)
    def close(self):self.closed=True

def worker():
    device=Dummy()
    class Session:
        rows=[]
        def action(self,row):self.rows.append(row)
    logs=Session()
    w=Witness("simulated_only",device)
    try:
        deadline=time.perf_counter()+1.
        while time.perf_counter()<deadline and w.ledger.last_report is None:time.sleep(.001)
        f,r=data(t=3700000,now=time.perf_counter())
        w.submit(f,r)
        w.submit(f,dict(r,found=False))
        until=time.perf_counter()+1.
        while time.perf_counter()<until and not logs.rows:
            w.drain(logs)
            time.sleep(.001)
        assert logs.rows and "#47" in w.note()
    finally:rec=w.close(logs)
    assert rec["matched"]==rec["attempted"]==device.sent==1 and not rec["error"]
    assert device.closed and not rec["unresolved"] and not w.t.is_alive()
    with contextlib.redirect_stderr(io.StringIO()):
        try:parse(["--latency-port","COM9"])
        except SystemExit as exc:assert exc.code==2
        else:raise AssertionError("ungated probe")
    print("PASS bounded worker, no coordinate no marker, session statistics and calibration gate")

if __name__=="__main__":
    ledgers()
    worker()
