"""Receive and recheck the FPGA's 30-byte CRC8-protected link diagnostics."""
from lab_wire import ROOT,Path,need,crc8,sys,struct,json,sha
from collections import Counter
from itertools import groupby
import time,datetime
sys.path.insert(0,str(ROOT/"software/host_pc"))
from serial_win32 import Win32Serial

def decode(b):
    seq,flag,addr,op,faults,drops,rounds,a,c,g,m,z,t,page=struct.unpack_from("<HBBBB9H",b,2)
    q=int.from_bytes(b[26:29],"little")
    for n in (1,2,4,8,16):q^=q>>n
    return dict(seq=seq,stage=flag&15,link=bool(flag&16),found=bool(flag&32),stable=bool(flag&64),overflow=bool(flag&128),
        addr=addr,op=op,read_errors=faults,drops=drops,rounds=rounds,bmsr1=a,bmsr2=c,gbsr=g,mode=m,
        confirm=z,tx_delay=t,page=page,sent=q)

def harvest(data):
    rows=[]
    count=0
    j=0
    while j<len(data):
        k=data.find(b"\xa5K",j)
        if k<0 or k+30>len(data):break
        raw=data[k:k+30]
        if crc8(raw[:-1])!=raw[-1]:count+=1;j=k+1;continue
        j=k+30
        rows.append(decode(raw))
    return rows,count

def summary(rows):
    reg=("bmsr1","bmsr2","gbsr","mode","confirm","tx_delay","page")
    result=[]
    for k,g in groupby([r for r in rows if r["stable"]],lambda t:t["stage"]):
        a=list(g)
        choices=Counter(tuple(x[h] for h in reg) for x in a)
        result.append(dict(stage=k,n=len(a),first=a[0]["seq"],last=a[-1]["seq"],up=sum(x["link"] for x in a),
                    count0=a[0]["sent"],count1=a[-1]["sent"],falls=a[-1]["drops"],read_err=a[-1]["read_errors"],
                    values=[[" ".join(f"{i:04x}" for i in w),n] for w,n in choices.most_common(4)]))
    return result

def report(folder):
    f=folder/"trace.bin"
    raw=f.read_bytes()
    rows,bad=harvest(raw)
    # COM9 is opened before SRAM loading, so the port can begin with a
    # completely different program's UART protocol. Preserve the raw bytes
    # and total candidate count. Discard no bad CRC inside the new run.
    from lab_observations import records
    checked,scope=records(folder)
    need(len(checked)==len(rows),"valid diagnostics outside the complete run")
    need(bad==scope['prior_crc_candidates'],"extra failed diagnostics")
    jumps=sum((a["seq"]+1)&65535!=b["seq"] for a,b in zip(rows,rows[1:]))
    data=dict(sha=sha(f),records=len(rows),bad_crc=bad,session=scope,discontinuous=jumps,
              overflow=sum(r["overflow"] for r in rows),intervals=summary(rows))
    for r in data["intervals"]:print(r,flush=True)
    with (folder/"summary.json").open("x") as out:json.dump(data,out,indent=2)
    need(len(rows)>=100 and not (scope["bad"] or jumps or data["overflow"]),"insufficient or invalid link record")
def capture(folder,seconds):
    need(folder.parent.parent==ROOT/"board_test_kit/results_v10" and folder.parent.name.startswith("wired_") and
         1<=seconds<=260,"wrong scope")
    folder.mkdir()
    dev=Win32Serial("COM9",921600,timeout_ms=70)
    try:
        at=datetime.datetime.now().astimezone().isoformat()
        with (folder/"trace.bin").open("xb") as f,(folder/"times.csv").open("x") as g:
            t=time.perf_counter()
            print(at,"COM9",flush=True)
            g.write("QPC,end_offset\n")
            while time.perf_counter()-t<seconds:
                b=dev.read(512)
                if b:
                    f.write(b)
                    g.write(f"{time.perf_counter()},{f.tell()}\n")
    finally:dev.close()
    report(folder)
if __name__=="__main__":capture(Path(sys.argv[1]).resolve(),int(sys.argv[2]))
