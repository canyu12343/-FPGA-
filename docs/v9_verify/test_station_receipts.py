"""Fault injection against session evidence. Generated or RTL inputs only."""
from check_contest_stream import SIM,ROOT,load
from test_contest_station import profile,Session,Profile,at_pixel,sample,Receiver
from contest_record_v9 import receipt,dump,sample_id
from contest_latency_v9 import Ledger,request
from contest_audit_v9 import verify,bound
from test_contest_latency import telemetry,response,data
import json,tempfile
from pathlib import Path


def must_fail(fn,tag):
    try:fn()
    except ValueError as e:assert tag in str(e),(tag,e)
    else:raise AssertionError("expected rejection: "+tag)


def check_bound():
    f,r=data()
    item=request(f,r)
    a=Ledger()
    list(a.receive(telemetry(46)+telemetry(47),7.01))
    m=a.issue(item,7.02)
    b,=a.receive(response(m,item["tick"]+1400000),7.03)
    assert bound(b,f,r)==b["upper_ms"]
    must_fail(lambda:bound(dict(b,upper_ms=9),f,r),"timing_bound")
    must_fail(lambda:bound(dict(b,reply_hex="00"*24),f,r),"uart_receipt")
    must_fail(lambda:bound(dict(b,frame_key=()),f,r),"frame_identity")
    print("PASS UART cross-check including corrupt, forged-delay and mismatched-frame records")


def main():
    f=load()
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        d=Path(tmp)
        s=Session(d,Profile(),None)
        rx=Receiver(Profile())
        rx.dec.counts["complete"]=301
        for i in range(301):
            row=dict(receipt(f),frame_id=i,generation=0,seconds=i/30.,
                     certificate=dict(f["certificate"],tick=i*900000))
            rx.receipts.append(row)
        s.collect(rx)
        last=dict(f,**row)
        s.shown(last)
        s.action(dict(kind="point",sample=at_pixel(last,222,77,None),crc32=last["crc32"],tick=last["certificate"]["tick"]))
        saved=sample(d,last,None)
        s.action(saved)
        result=s.finish(rx,10.008,"")
        reply=verify(d)
        assert reply["source"]=="offline_test" and reply["transport"] and not reply["field_accuracy_verified"]
        assert reply["saved"]==1 and reply["upper_ms"] is None
        (d/"summary.json").write_text(dump(dict(result,capture_fps=999)))
        must_fail(lambda:verify(d),"transport_summary")
        (d/"summary.json").write_text(dump(result))
        with (d/"actions.jsonl").open("a") as out:out.write("{}\n")
        must_fail(lambda:verify(d),"actions.jsonl")
    print("PASS independent full-session accounting, saved frame hash, no timing claim and corrupted evidence")
    check_bound()

if __name__=="__main__":main()
