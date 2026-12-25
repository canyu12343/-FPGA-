"""Build an isolated, fully elaborated VGA engine with just one replaced file."""
from component_sim_build import source as original,need,write,ROOT,HERE,Path,sha,read,re,json,encode,digest,sys
from aperture_stage_v10 import make,QUEUE,RTL

def folder(n):
    need(re.fullmatch(r"acengine_\d{8}_\d{6}_\d{3}",n),"engine name")
    d=ROOT/".sim_out/v10"/n
    need(d.resolve()==d,"unexpected path")
    return d

def source(parent,mode):
    old,manifest=original(parent)
    f="ad_census7_omni.v"
    files={**old,f:make(mode,old[f])}
    hashes={k:digest(v) for k,v in files.items()}
    need({k for k,v in hashes.items() if v!=manifest["files"][k]}=={f},"unintended RTL change")
    return files,dict(parent=parent,baseline=manifest,mode=mode,files=hashes,
           grid=manifest["grid"],model=sha(HERE/"aperture_v10.py"),
           sources={p.name:sha(p) for p in (Path(__file__),QUEUE,RTL,HERE/"aperture_stage_v10.py",
                                           HERE/"build_aperture_v10.ps1")})
def stage(n,parent,mode):
    d=folder(n)
    files,cfg=source(parent,int(mode))
    (d/"src").mkdir(parents=True)
    for k,v in files.items():write(d/"src"/k,v)
    write(d/"manifest.json",encode(json.dumps(cfg,indent=2,sort_keys=True)))

def verify(n):
    d=folder(n)
    s=json.loads((d/"manifest.json").read_bytes())
    files,expected=source(s["parent"],s["mode"])
    need(s==expected and set(files)==set(k.name for k in (d/"src").iterdir()) and
         all((d/"src"/k).read_bytes()==v for k,v in files.items()),"input changed")
    exe=d/"obj/check.exe"
    need(exe.resolve()==exe and sha(exe)==read(d/"signed.txt").strip().lower(),"executable changed")
    return d,exe,s

if __name__=="__main__":
    if len(sys.argv)==4:stage(*sys.argv[1:])
    else:print("VERIFIED",verify(sys.argv[1])[0].name)

