"""Build the exact same finite rate sweep as lab_wire with the guarded PHY."""
from lab_wire import (path,BASE,HERE,datetime,outputs,observe,encode,read,write,sha,ip,test,digest,need,
                      os,sys,json,Path)
from test_phy_guard import proof,PHY

def contents(dst,local):
    src=outputs(dst,local)
    src["lab_phy_v10.v"]=encode(observe(read(PHY)))
    return src

def seal(d,dst,local,name):
    files=contents(dst,local)
    s=d/'src'
    need({f.name for f in s.iterdir()}==set(files) and
         all((s/k).read_bytes()==b for k,b in files.items()),"wrong hardware sources")
    need(read(d/"test.log").count("PASS ")==1 and 'FATAL' not in read(d/"test.log"),"bad UART/Ethernet")
    return dict(phy=proof(name),files={n:digest(b) for n,b in files.items()},adapter=digest(dst+ip(local)),
                builder=sha(Path(__file__)),meter=sha(HERE/"lab_wire.py"),test=sha(HERE/"tb_lab_meter_v10.v"),
                uart=sha(d/"uart.bin"),udp=sha(d/"test.log"))

def verify_guarded(name,dst,local):
    d=path(name)
    r=json.loads(read(d/"inputs.json"))
    need(r["receipt"]==seal(d,dst,local,r["receipt"]["phy"]["name"]) and
         r["simulation"]["phases"]==6 and r["simulation"]["records"]==180 and
         r["simulation"]["packets"]==292 and all(r["simulation"][k]==r["receipt"][k] for k in ("udp","uart")),
         "proof, inputs or hardware changed")
    return d

def make(dst,local,name):
    proof(name)
    d=BASE/("lab_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    src=d/"src"
    src.mkdir(parents=True)
    print(d.name,flush=True)
    for n,b in contents(dst,local).items():write(src/n,b)
    report=test(d,dst,local)
    receipt=seal(d,dst,local,name)
    write(d/"inputs.json",encode(json.dumps(dict(receipt=receipt,simulation=report),sort_keys=True)))
    verify_guarded(d.name,dst,local)
    print("PASS",report["packets"],report["records"],flush=True)

if __name__=="__main__":make(bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-","")),sys.argv[1],sys.argv[2])
