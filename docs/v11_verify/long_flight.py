"""Build an isolated longer sensor exercise. No change to Verilog or the sealed E95 flight."""
from dev_pixels import WORK, Path, get, require, sha, sys, store
from bus_build import check as prior
import hashlib, re

N=42
HARNESS="continuous_wire_v10.cpp"


def home(key):
    require(re.fullmatch(r"extend_\d{8}_\d{6}_\d{3}",key),"series")
    d=WORK/key
    require(d.resolve()==d,"path")
    return d

def generate(parent):
    ctrl,_,meta=prior(parent)
    src={k:(ctrl/"src"/k).read_bytes() for k in meta["files"]}
    b=src[HARNESS]
    require(b.count(b"frames<=10")==1,"harness")
    src[HARNESS]=b.replace(b"frames<=10",f"frames<={N}".encode())
    digests={k:hashlib.sha256(v).hexdigest() for k,v in src.items()}
    require({k for k in digests if digests[k]!=meta["files"][k]}=={HARNESS},"unexpected logic change")
    sealed=dict(parent=parent,control=sha(ctrl/"manifest.json"),run=meta["run"],
                count=N,epoch=meta["epoch"],files=digests,
                build=sha(Path(__file__).with_name("build_long.ps1")),code=sha(Path(__file__)))
    return src,sealed


def check(key):
    d=home(key)
    meta=get(d/"manifest.json")
    _,expected=generate(meta["parent"])
    require(expected==meta and {p.name:sha(p) for p in (d/"src").iterdir()}==meta["files"],"stage")
    exe=d/"obj/check.exe"
    require(exe.resolve()==exe and exe.is_file() and
            sha(exe)==(d/"signed.txt").read_text("ascii").strip().lower(),"binary")
    return d,exe,meta


if __name__=="__main__":
    _,cmd,key,*args=sys.argv
    if cmd=="stage":
        d=home(key)
        src,proof=generate(*args)
        (d/"src").mkdir(parents=True,exist_ok=False)
        for k,b in src.items():
            with (d/"src"/k).open("xb") as f:f.write(b)
        store(d/"manifest.json",proof)
    elif cmd=="verify":print(check(key)[0].name,"COMPILED")
    else:raise ValueError(cmd)
