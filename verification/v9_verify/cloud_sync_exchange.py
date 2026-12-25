"""Exchange a sealed UART top with a Linux worker. No board access; no data corpus."""
import argparse,base64,binascii,hashlib,io,json,re,subprocess,sys,tempfile,zipfile
from pathlib import Path
from report_io import ROOT,SIM,sha,need,verify_files
sys.path.insert(0,str(ROOT/"software/host_pc"))
from com9_verify_v9 import Audit
BOARD=ROOT/"hardware/pds_board_vga64/sync_v9"
SNAP=SIM/"sync_pds_20261220_142930_610"
HERE=Path(__file__).resolve().parent
QUEUE=ROOT/"verification/board_test_kit/results_v9/dot"
def digest(b):return hashlib.sha256(b).hexdigest()


def pack():
    names=[ROOT/n for n in (BOARD/"sources.txt").read_text().splitlines()]
    pins=[BOARD/k for k in ("sources.txt","build.tcl","build.ps1","sync_v9.fdc")]
    verify_files(SNAP,[*names,*pins])
    need(len(names)==18,"board files")
    extra=[HERE/k for k in ("tb_sccb_sensor_v9.sv","tb_sync_system_v9.sv","sim_sync_system_v9.cpp","cloud_sync.py")]
    files={p.name:p.read_bytes() for p in [*names,*extra]}
    for p in names:
        need(p.relative_to(ROOT/"hardware").parts[0] in ("pds_board_vga64","fpga_sys","fpga_core"),str(p))
    for name,b in files.items():
        need(not re.search(rb"(?i)[a-z]:[\\/]|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343",b),name)
        # There is one explanatory comment in the legacy DVP implementation.
        if b"01_code" in b:
            need(name=="dvp_down4_fb_v61.v" and all(s.strip().startswith(b"//") for s in b.splitlines() if b"01_code" in s),"reference")
    job=dict(files={k:digest(b) for k,b in files.items()},rtl=[p.name for p in [*extra[:2],*names]])
    files["job.json"]=json.dumps(job,indent=2,sort_keys=True).encode("ascii")
    fp=digest(files["job.json"])
    out=io.BytesIO()
    with zipfile.ZipFile(out,"w") as z:
        for k in sorted(files):
            info=zipfile.ZipInfo(k,(2026,12,20,0,0,0))
            info.create_system=0
            z.writestr(info,files[k],compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
    return QUEUE/("PG200_SYNC_"+fp[:12]+".zip"),out.getvalue(),fp


def gray_crc(eye):
    pixels=bytearray()
    for y in range(120):
        for x in range(eye*7,160+eye*7):
            v=((x*71+y*23+x*y*17)^((x*x*19+y*y*7)//4))%256
            g=((v>>2)*4+v//64)
            r=((v>>3)*8+v//32)
            pixels.append((r+g)//2)
    return binascii.crc_hqx(pixels,0xffff)


def audit(expected):
    z,b,fp=pack()
    path=QUEUE/"return"/("sync_"+fp[:12]+".json")
    need(z.read_bytes()==b and sha(path)==expected and path.stat().st_size<100000,"artifact")
    r=json.loads(path.read_bytes())
    need(r["os"]=="Linux" and r["manifest"]==fp and r["build_rc"]==0 and set(r["cases"])=={"0","1"},"partial build")
    depths=set()
    for tag,v in r["cases"].items():
        bad=int(tag)
        n=2 if bad else 15
        wire=base64.b64decode(v["wire"],validate=True)
        need(v["wire_sha256"]==digest(wire) and len(wire)%58==0 and v["depth_bytes"]==38400,"wire")
        need(v["rc"]==0 and v["run"].count("REPLAY n=")==n and "FAIL" not in v["run"],"replay")
        m=re.search(r"PASS sync short=(\d+) ticks=(\d+) replays=(\d+) wire_bytes=(\d+) pixels=(\d+) skew=(-?\d+) patch=(\d+)/9888",v["run"])
        need(m and int(m[1])==bad and 0<int(m[2])<50000000 and int(m[3])==n and int(m[4])==len(wire)
             and int(m[5])==19200*n and abs(int(m[6])+105)<=5 and int(m[7])*100>=95*9888,"counters")
        raw=Audit()
        rows=list(raw.feed(wire))
        need(len(rows)*58==len(wire) and raw.bad==0 and raw.events==n,"byte count")
        need(not any(p["overflow"] or p["vts_failed"] or p["init_err_flags"] for p in rows),"error")
        need(any(r["status"]&64 for r in rows)==bool(bad) and v["run"].count("REJECT ticks=")==bad,"fault handling")
        need((not raw.errors) if not bad else (raw.errors<= {"lost_lock"}),"outage")
        need(raw.signature[:2]==(gray_crc(0),gray_crc(1)),"image signature")
        need(all(x["corrections"]==1 and abs(x["dt_cyc"]+105)<=5 for x in rows if x["locked"]),"lock")
        depths.add((v["depth_sha256"],raw.signature[-1]))
        print("PASS",tag,v["seconds"],raw.summary())
    need(len(depths)==1,"replay differs after short frame")
    return path,r


def send():
    z,b,fp=pack()
    with tempfile.TemporaryDirectory(dir=SIM) as d:
        with zipfile.ZipFile(io.BytesIO(b)) as archive:
            need(archive.testzip() is None,"zip")
            archive.extractall(d)
        subprocess.run([sys.executable,"-B","-s","cloud_sync.py","--check"],cwd=d,check=True)
    if z.exists():need(z.read_bytes()==b,"sealed")
    else:
        with z.open("xb") as f:f.write(b)
    print(z,len(b),digest(b),fp)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--receive")
    a=p.parse_args()
    if a.receive:audit(a.receive)
    else:send()
