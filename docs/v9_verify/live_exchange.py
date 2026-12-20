"""Export a deidentified source subset and verify returned OSC9 functional evidence."""
from test_pair_boundary import check_sources,LIVE
from check_contest_stream import SIM,ROOT,SMOKE,inputs,sha,BENCH
from cloud_contest_exchange import QUEUE
from cloud_live import hashb,CASES,WARP,TOP,vector,stimulus,check
import re,argparse,sys,json,zipfile,io,subprocess,tempfile


def pack():
    check_sources()
    inputs(SIM/SMOKE)
    orig=SIM/SMOKE/"src"
    files={}
    for k in (LIVE/"sources.txt").read_text().splitlines():
        p=ROOT/k
        if re.search(r"/(io_clocks_v8|ov5640_dual_init_sync|vts_servo_fine_v9|phy_v8)\.v$",k):continue
        b=p.read_bytes()
        if p.parent!=LIVE:check(b==(orig/p.name).read_bytes(),k)
        files[p.name]=b
    for k in (TOP+".sv","sim_contest_stream_v9.cpp","dot_worker.py","cloud_contest.py","live_fixtures.py","cloud_live.py"):
        files[k]=(BENCH/k).read_bytes()
    check(len(files)==49,"manifest")
    for k,b in files.items():
        check(not re.search(rb"(?i)[a-z]:[\\/]|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343|01_code",b),k)
    manifest=files["job.json"]=json.dumps({k:hashb(b) for k,b in files.items()},sort_keys=True,indent=2).encode("ascii")
    fp=hashb(manifest)
    out=io.BytesIO()
    with zipfile.ZipFile(out,"w") as z:
        for name in sorted(files):
            info=zipfile.ZipInfo(name,(2026,12,20,0,0,0))
            info.create_system=0
            z.writestr(info,files[name],compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
    return QUEUE/("PG200_boundary_"+fp[:12]+".zip"),out.getvalue(),fp


def send():
    z,b,fp=pack()
    with tempfile.TemporaryDirectory(dir=SIM) as d:
        with zipfile.ZipFile(io.BytesIO(b)) as f:
            check(f.testzip() is None,"zip")
            f.extractall(d)
        subprocess.run([sys.executable,"-B","-s","cloud_live.py","--check"],cwd=d,check=True)
    if z.exists():check(z.read_bytes()==b,"sealed")
    else:
        with z.open("xb") as f:f.write(b)
    print(z,len(b),hashb(b),fp)


def audit(expected):
    z,b,fp=pack()
    p=QUEUE/"return"/("osc9_live_"+fp[:12]+".json")
    check(z.read_bytes()==b and sha(p)==expected and p.stat().st_size<130000,"archive")
    data=json.loads(p.read_bytes())
    check(data["manifest"]==fp and data["system"]=="Linux" and set(data["cases"])=={"identity","synthetic"},"receipt")
    old=QUEUE/"return/osc9_1a104b930c0a.json"
    check(sha(old)=="093da0246d0a3a0c20b0869f5d3e123ee7b6a27df7704a5865955eb1f9996912","reference")
    refs=json.loads(old.read_bytes())["cases"]["valid"]["frames"]
    for tag,warp in (("identity",False),("synthetic",True)):
        t=data["cases"][tag]
        header,grid=vector(warp)
        check(t["header"]==hashb(header.encode("ascii")) and t["grid"]==hashb(grid.encode("ascii")) and
              t["pattern"]==hashb(stimulus(warp)) and t["compile"]==0,"profile / build")
        cases=WARP if warp else CASES
        check(set(t["cases"])=={x[0] for x in cases},"case coverage")
        for k,n,skew,mode in cases:
            res=t["cases"][k]
            log=res["log"]
            check("failure" not in res and "FAIL" not in log and "PASS" in log and res["exit"]==0,k+" monitor")
            if mode==4:
                check(res["blocked"] and "PASS exact gate" in log,k)
                print("PASS",k,"rejected")
                continue
            nums={u:int(v) for u,v in re.findall(r"([a-z_]+)=(-?\d+)",log)}
            ids=[str(i+1) for i in range(n) if not(i==1 and mode in (1,2))]
            check(nums["accepted"]==nums["display"]==nums["done"]==len(ids) and
                  nums["killed"]==nums["drops"]==nums["lost"]==n-len(ids) and
                  nums["over"]==nums["overflow"]==nums["skip"]==0 and
                  0<nums["raw_fifo_peak"]<16384 and 0<=nums["peak_net"]<32 and
                  0<=nums["peak_left"]<16 and 0<=nums["peak_right"]<16 and nums["last_display"]==n,k+" accounting")
            if mode==5:check(nums["deferred"]>=n-1 and 0<nums["wait_peak"]<18500,k+" boundary")
            check(list(res["frames"])==ids and list(res["stats"])==([] if mode==3 else ids),k+" frames")
            check(res["packets"]==nums["wire"]//1494 and nums["wire"]%1494==0,"wire length")
            if mode in (1,2):check(0<res["counts"]["2"]<1600,k+" partial")
            else:check(res["packets"]==(0 if mode==3 else 1600*n),k+" network")
            for frame in ids:
                entry=res["frames"][frame]
                body=entry["payload"]
                if not warp:check(body==refs[str((int(frame)-1)%3+1)]["payload"],k+" vs original")
                else:
                    check(body==t["cases"]["remap"]["frames"][frame]["payload"] and
                          body!=refs[frame]["payload"],"independent fractional remap")
                check(entry["near"]>=.99*39900,k+" disparity")
                if mode!=3:
                    s=res["stats"][frame]
                    check(abs(s[1]+skew*1.125)<=3 and s[2:4]==[1800,1800] and 0<s[5]<=1350000 and
                          s[6]==entry["invalid"] and 0<s[4]<=s[-1],k+" certificate")
                    if warp:
                        check((s[11]>>10)&3==entry["alarm"] and entry["led"]==(1,2,4,6)[entry["alarm"]],k+" LED")
                    else:check(s[11]&0x1fff==0x0fff,k+" diagnostic")
            print("PASS",k,ids,res["packets"],nums["deferred"],nums["wait_peak"])
    return p,data


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--receive")
    a=ap.parse_args()
    if a.receive:audit(a.receive)
    else:send()
