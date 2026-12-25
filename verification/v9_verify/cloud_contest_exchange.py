"""Ship the audited OSC9 integration bench only. Compare its output with an older wire format."""
import argparse,io,json,re,subprocess,sys,tempfile,zipfile
from check_contest_stream import SIM,ROOT,BENCH,SMOKE,inputs,sha,text
from report_io import need
from cloud_contest import CASES,hashb,make_stimulus,table
SNAP=SIM/"contest_pds_20261220_145956_621"
QUEUE=ROOT/"verification/board_test_kit/results_v9/dot"


def pack():
    inputs(SIM/SMOKE)
    src=SIM/SMOKE/"src"
    files={p.name:p.read_bytes() for p in src.glob("*.v")}
    need(len(files)==41 and len(list((SNAP/"src").glob("*.v")))==45,"snapshot")
    for k,b in files.items():need(b==(SNAP/"src"/k).read_bytes(),k)
    for p in [src/"tb_contest_stream_v9.sv",src/"sim_contest_stream_v9.cpp",BENCH/"cloud_contest.py",BENCH/"dot_worker.py"]:
        files[p.name]=p.read_bytes()
    for name,s in zip(("depth_profile.vh","grid_boot.hex"),table(False)):
        for folder in (src,SNAP/"src"):
            content=text(folder/name).replace((folder/"grid_boot.hex").as_posix(),"grid_boot.hex")
            need(s.splitlines()==content.splitlines(),"simulation vs implementation "+name)
        files[name]=s.encode("ascii")
    need(len(files)==47,"manifest")
    for k,b in files.items():
        need(not re.search(rb"(?i)[a-z]:[\\/]|blind_eval|teammate_field_kit|datasets_external|@gmail\.com|PRIVATE KEY|canyu12343|01_code",b),k)
    files["job.json"]=json.dumps({k:hashb(b) for k,b in files.items()},sort_keys=True,indent=2).encode("ascii")
    fp=hashb(files["job.json"])
    out=io.BytesIO()
    with zipfile.ZipFile(out,"w") as z:
        for k in sorted(files):
            info=zipfile.ZipInfo(k,(2026,12,20,0,0,0))
            info.create_system=0
            z.writestr(info,files[k],compress_type=zipfile.ZIP_DEFLATED,compresslevel=9)
    return QUEUE/("PG200_OSC9_"+fp[:12]+".zip"),out.getvalue(),fp


def audit(expected):
    z,b,fp=pack()
    path=QUEUE/"return"/("osc9_"+fp[:12]+".json")
    need(z.read_bytes()==b and sha(path)==expected and path.stat().st_size<100000,"artifact")
    r=json.loads(path.read_bytes())
    need(r["system"]=="Linux" and r["manifest"]==fp and r["compile"]==0 and
         set(r["cases"])=={c[0] for c in CASES},"incomplete run")
    old=json.loads((QUEUE/"return"/"io_compare.json").read_bytes())["ports"]["result"]
    img=make_stimulus(27,False)
    n=640*480
    sw=b"".join(img[n*(i^1):n*((i^1)+1)] for i in range(6))
    need(old["seed"]==27 and old["swap"] and old["pattern"]==hashb(sw) and r["pattern"]==hashb(img),"stimulus")
    hashes={str(d["frame"]):d["sha256"] for c in old["cases"] for d in c["core"]}
    known={}
    for tag,count,skew,mode in CASES:
        c=r["cases"][tag]
        log=c["log"]
        need(c["exit"]==0 and "failure" not in c and "FAIL" not in log and log.count("PASS ")==1,
             tag+" "+str(c.get("failure",""))+" "+log[-500:])
        if mode==4:
            need(c["blocked"] and "PASS exact gate" in log,"phase rejection")
            print("PASS exact skew exclusion")
            continue
        fields={k:int(v) for k,v in re.findall(r"([a-z_]+)=(-?\d+)",log)}
        ids=[str(i) for i in range(1,count+1) if not(mode in (1,2) and i==2)]
        need(fields["accepted"]==fields["done"]==fields["display"]==len(ids)
             and fields["killed"]==fields["drops"]==fields["lost"]==count-len(ids)
             and fields["skip"]==fields["over"]==fields["overflow"]==0 and fields["last_display"]==count
             and 0<fields["raw_fifo_peak"]<16384 and 0<=fields["peak_net"]<32,"accounting")
        need(list(c["frames"])==ids and list(c["stats"])==([] if mode==3 else ids),"frame IDs")
        for key,f in c["frames"].items():
            need(f["near"]>=39501 and f["previous"]==hashes[key],"pixel regression "+key)
            need(f["payload"]==known.setdefault(key,f["payload"]),"inconsistent content")
            if mode!=3:
                s=c["stats"][key]
                need(abs(s[1]+1.125*skew)<=3 and s[2]==s[3]==1800 and 0<s[5]<=1350000 and
                     c["counts"][key]==1600 and f["invalid"]==s[6],"descriptor")
        if mode in (1,2):need(0<c["counts"]["2"]<1600,"partial commit")
        need(c["packets"]==sum(c["counts"].values())==fields["wire"]//1494,"packet count")
        print("PASS",tag,ids,c["packets"],fields["peak_net"],fields["raw_fifo_peak"])
    return path,r


def send():
    z,b,fp=pack()
    with tempfile.TemporaryDirectory(dir=SIM) as d:
        with zipfile.ZipFile(io.BytesIO(b)) as archive:
            need(archive.testzip() is None,"zip")
            archive.extractall(d)
        subprocess.run([sys.executable,"-B","-s","cloud_contest.py","--check"],cwd=d,check=True)
    if z.exists():need(z.read_bytes()==b,"sealed")
    else:
        with z.open("xb") as f:f.write(b)
    print(z,len(b),hashb(b),fp)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--receive")
    a=p.parse_args()
    if a.receive:audit(a.receive)
    else:send()
