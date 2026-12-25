"""Match PHY test signals to the live design's physical ports and full STA."""
from lab_wire import (ROOT,BASE,PORTS,Path,verify,read,need,sha,os,sys,re,json)
from lab_guard import verify_guarded
from lab_wire import path
sys.path.insert(0,str(ROOT/"verification/v9_verify"))
from report_station_pds import sta

def check(name,dst,local):
    guarded="receipt" in json.loads(read(path(name)/"inputs.json"))
    d=(verify_guarded if guarded else verify)(name,dst,local)
    log=read(d/"build.log")
    need("LAB_V10_COMPLETE" in log and "END "+name in read(d/"status.log") and
         "Adm-4096" not in log and not re.search(r"^E:|^C: DRC-",log,re.M),"incomplete build or diagnostics")
    p=d/"prj_tasks/pnr_1"
    bit=p/"generate_bitstream/lab_board_v10.sbit"
    sta_file=p/"report_timing/lab_board_v10.rtr"
    usage=p/"place_route/lab_board_v10.ror"
    pinout=p/"place_route/lab_board_v10_prr_route_optimize.prt"
    fdc=d/"src/io_v8.fdc"
    actual=[row.split("|") for row in read(pinout).splitlines()]
    pins=[(r[4],r[0]) for r in actual if len(r)>=7 and r[4]]
    want=re.findall(r"\{p:([^}]+)\} \{PAP_IO_LOC\} \{(\w+)\}",read(fdc))
    need(len(pins)==len(want)==len(PORTS) and dict(pins)==dict(want)
         and set(dict(want))==PORTS and len(set(dict(pins).values()))==len(pins),"package mismatch")
    timing=read(sta_file)
    rate=("clk_27m","mac125")
    clocks,parts,passed=sta(timing,read(usage),rate)
    need(passed and all(v["wns"]>0 for v in clocks.values()),"internal timing not closed")
    need(bit.stat().st_size>10000 and bit.resolve().parent==p/"generate_bitstream","invalid SRAM image")
    return dict(run=name,bench=True,no_video=True,guarded=guarded,test_seconds=8*(2**30)/125.e6,
                port=52012,pass_internal=True,clocks=clocks,parts=parts,pins=dict(want),file=bit.as_posix(),
                sha=sha(bit),reports={f.name:sha(f) for f in [d/"inputs.json",sta_file,usage,pinout,d/"build.log",fdc]})
if __name__=="__main__":
    mac=bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-",""))
    print(json.dumps(check(sys.argv[1],mac,sys.argv[2]),separators=(",",":")))
