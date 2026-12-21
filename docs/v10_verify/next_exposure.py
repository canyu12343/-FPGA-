"""Causal table commands from exposure 0 to the independently noisy exposure 1.

The sensor fixture is isolated from the hardware scoreboard. The only design
inputs are a previously sealed 32-byte command and raw left/right luma. There
is no label input, no optical-flow warp, no truth bypass, and no fresh match
on PC. This reads only the frozen TRAIN render and its exposure digests.
"""
from train_io import ROOT,OUT,SIM,Path,sys,sha,np,store,get,require,stamp
from placement_matrix import poses,observation,rgb_luma
import subprocess,os,json,hashlib,re,shutil,time
FIX="attached_20261221_144318_300"
PIN="211ff4f53f69de85ed3f7733c51a49a36527fbff4640a70f46bf870825f63ef1"
ORIGINAL="rtl_pairs_20261221_140039_092"
EXPOSURES={"carton":"da410cb9d8d9c1c04238558f8ec844e9490ff695d0b04810aa7fbd0e08d569f3",
           "white":"23b94f29b0b6da698b1d72e1433be108a252c4f2c7ca5089368fc50fb86d28b3"}
N=80

def approved():
    source=SIM/FIX
    base=SIM/ORIGINAL
    evidence=OUT/(FIX+".json")
    require(sha(evidence)==PIN,"reference")
    original=get(evidence)
    command=get(source/'commands.json')
    require(command["source"]==ORIGINAL and not command["partial"] and original["frames"]==84 and
            sha(source/"commands.json")==original["inputs"] and sha(source/"design.json")==original["design"] and
            sha(source/"veril/check.exe")==original["simulator"] and sha(base/"index.json")==command["inputs"] and
            sha(OUT/(ORIGINAL+".json"))==command["replay_reference"],"changed camera or executable")
    frozen={}
    for group,ref in EXPOSURES.items():
        e=ROOT/".sim_out/v9/pose_burst"/("mean01_"+group)
        require(sha(e/"complete.json")==ref,"unapproved exposure bank")
        p=get(e/"complete.json")
        require(sha(e/"sources.json")==p["sources"] and sha(e/"progress.jsonl")==p["records"],"render evidence")
        cfg=get(e/"sources.json")
        require(cfg["frames"]==8 and cfg["group"]==group and all(sha(ROOT/f)==h for f,h in cfg["sources"].items()),
                "changed sensor")
        for k,v in enumerate((e/"progress.jsonl").read_bytes().splitlines()):
            x=json.loads(v)
            require(x["index"]==k and k<80 and len(x["files"])==2 and
                    all(len(t)==len(set(t))==8 for t in x["files"]),"exposures")
            frozen[f"{group}_{k:03}.npz"]=(x["source"],x["files"])
    records=[]
    for j,item in enumerate(get(base/"index.json")["rows"][:N],1):
        name=item["key"]
        trig=command["items"][j-1]
        source_sha,frames=frozen[name]
        path=source/f"cfg_{j:03}.bin"
        require(item["frame"]==trig["frame"]==j and item["src"]==source_sha and
                item["sha"]==trig["left_right"]==sha(base/f"lr_{j:03}.bin") and
                trig["packet"]==sha(path) and path.stat().st_size==32 and trig["ok"]==1 and
                trig["output"]==sha(base/f"depth_{j:03}.bin"),"wrong prior")
        records.append(dict(j=j,name=name,cmd=trig["packet"],raw0=item["sha"],eyes=[t[1] for t in frames],
                            previous=trig["output"]))
    require(len(records)==N and len({r["name"] for r in records})==N,"roster")
    return dict(train_only=True,physical=False,previous=FIX,prior_digest=PIN,first=ORIGINAL,
                executable=original["simulator"],exposure=1,rows=records,exposure_pins=EXPOSURES,
                author=sha(Path(__file__)))

def path(name):
    require(re.fullmatch(r"exposure_\d{8}_\d{6}_\d{6}",name),"run")
    return SIM/name

def validate(d,manifest):
    for rec in manifest["rows"]:
        j=rec["j"]
        b=(d/f"lr_{j:03}.bin").read_bytes()
        require(len(b)==2*720*1280 and hashlib.sha256(b).hexdigest()!=rec["raw0"] and
                [hashlib.sha256(eye).hexdigest() for eye in (b[:921600],b[921600:])]==rec["eyes"] and
                sha(d/f"cfg_{j:03}.bin")==rec["cmd"],"independent exposure check")
    require(len(list(d.glob('lr_*.bin')))==N and len(list(d.glob('cfg_*.bin')))==N,"inventory")

def stage(d,manifest):
    design=list(poses())
    for rec in manifest["rows"]:
        name=rec["name"]
        group,k=name[:-4].split("_")
        a=design[int(k)]
        require(tuple(a["size"])==(1280,720),"wrong raster")
        j=rec["j"]
        shutil.copyfile(SIM/FIX/f"cfg_{j:03}.bin",d/f"cfg_{j:03}.bin")
        with (d/f"lr_{j:03}.bin").open("xb") as out:
            for eye in (0,1):
                signal=observation(a,eye,group,return_signal=True)
                rng=np.random.default_rng(a["seed"]+11107+eye+109873)
                img=rgb_luma(signal+rng.normal(0.,1.25,signal.shape))
                raw=img.tobytes()
                require(hashlib.sha256(raw).hexdigest()==rec["eyes"][eye],"not frozen exposure 1")
                out.write(raw)
                del signal,img,raw
        if j%10==0:print("verified exposures",j,flush=True)
    validate(d,manifest)
    print(store(d/"manifest.json",manifest),flush=True)

def execute(d):
    x=approved()
    require(x==get(d/"manifest.json") and not (d/'run.log').exists(),"changed run")
    validate(d,x)
    exe=SIM/FIX/"veril/check.exe"
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;D:/cerc01/oss-cad-suite/bin;"+os.environ["PATH"])
    with (d/"run.log").open("xb") as log:
        with subprocess.Popen([str(exe),str(N),str(d)],env=env,cwd=d,
                              stdout=subprocess.PIPE,stderr=subprocess.STDOUT) as p:
            for b in p.stdout:
                log.write(b)
                if b.startswith(b"frame="):
                    log.flush()
                    print(time.strftime("%H:%M:%S"),b[:61].decode(),flush=True)
        require(p.returncode==0,"full simulation")
    require(sha(exe)==x["executable"],"executable drift")
    print("PASS simulation",sha(d/"run.log"),flush=True)

if __name__=="__main__":
    if sys.argv[1:]==["--stage"]:
        d=path("exposure_"+stamp())
        d.mkdir()
        print(d.name,flush=True)
        stage(d,approved())
    elif len(sys.argv)==3 and sys.argv[1]=="--run":execute(path(sys.argv[2]))
    else:raise ValueError("use --stage or --run ID")
