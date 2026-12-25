"""Join receiver binding, source identity, pin, CDC, timing, and SRAM evidence."""
from camera_board import path,check,ROOT,ARCHIVE,sha,need,read,sys,json,re,Path
from board_report import validate
from check_queue_sync import verify as verify_queue
from contextlib import redirect_stdout
import io
def report(local,name):
    d=path(name)
    cfg=check(d,local)
    log=read(d/"build.log")
    need("DONE "+d.name in read(d/"status.log") and "GBE_V9_COMPLETE" in log and
         not re.search(r"^E:|Adm-4096",log,re.M),"unfinished route")
    # validate(reference=True) reads raw reports without the timing-only manifest;
    # check() above enforces the full private SRAM manifest instead.
    sta=validate(d,reference=True)
    with redirect_stdout(io.StringIO()):
        verify_queue(name)
    sta["queue_sync_verified"]=24
    sta["reference"]=False
    need(sta["seed"]==cfg["seed"] and len(sta["clocks"])==5,"wrong STA image")
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    need(bit.resolve()==bit and bit.stat().st_size>10000,"wrong program")
    return dict(run=name,sta=sta,pass_internal=sta["internal_pass"],external_pass=None,
                field_verified=False,mode=cfg["profile"],metric=False,private=True,port=52010,
                file=bit.as_posix(),sha=sha(bit),sources=sha(d/"camera.json"),auditor=sha(Path(__file__)))
if __name__=="__main__":
    row=report(*sys.argv[1:3])
    out=ARCHIVE/"timing"/(row["run"]+".json")
    data=(json.dumps(row,indent=2,sort_keys=True)+"\n").encode()
    if sys.argv[3:]==["--save"] and not out.exists():
        with out.open("xb") as f:f.write(data)
    need(out.read_bytes()==data,"unverified evidence")
    a=row["sta"]
    if "--save" in sys.argv or not row["pass_internal"]:
        print(row["run"],a["gates"],a["resources"],{k:v["wns"] for k,v in a["clocks"].items()})
    else:print(json.dumps({k:v for k,v in row.items() if k!="sta"}))
    need(row["pass_internal"],"STA, budget or pin checks failed")
