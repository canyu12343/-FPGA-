"""Compile exactly the HD frontier candidate, feed the signed TRAIN roster.

The old stereo reference and all pixel files are opened read-only. Compare
every L/R/Q6/C/refine byte during replay. Never construct scenes or use labels.
"""
from region_hd_stage import (ROOT,BASE,HERE,Path,sha,json,require,re,sys,hashlib,write,TOP,CCL,
                             artifact,check,once,config)
SIM=ROOT/".sim_out/v10"
OUT=ROOT/"board_test_kit/results_v10"
REF="rtl_pairs_20261221_140039_092"
PIN="9cea32f4aa1e725189ae15d2ad2df474e2c805cfccac76fe84d151b8c18b1d22"

def get(p):return json.loads(p.read_bytes())

def verified(check_files=False):
    f=OUT/(REF+".json")
    d=SIM/REF
    require(sha(f)==PIN and d.resolve()==d,"roster")
    r=get(f)
    u=d/"index.json"
    require(sha(u)==r["manifest"] and sha(d/"run.log")==r["runlog"] and r["train_only"] and
            not r["physical"] and r["frames"]==len(r["samples"])==84,"reference")
    idx=get(u)
    require(idx["driver"]==sha(d/"src/driver.cpp") and idx["recipe"]==r["recipe"]==config()["recipe_hash"] and
         len(idx["rows"])==84 and len(idx["rtl"])==23,"index")
    if check_files:
        for j,(a,b) in enumerate(zip(idx["rows"],r["samples"]),1):
            require(a["frame"]==b["seq"]==j and sha(d/f"lr_{j:03d}.bin")==a["sha"] and
                    sha(d/f"depth_{j:03d}.bin")==b["sha"],"inputs changed")
    return d,idx,r

def driver(d):
    s=(d/"src/driver.cpp").read_bytes()
    s=once(s,'locator=%d valid=%u','locator=%d regions=%u pop=%u largest=%u hash=%u valid=%u')
    s=once(s,"f,dut->loc_result_valid","f,dut->check_regions,dut->check_pop,dut->check_big,dut->check_checksum,dut->loc_result_valid")
    s=once(s,'file=fopen(path,"wb");','file=fopen(path,"rb");')
    s=once(s,'if(!file || fwrite(out,1,sizeof(out),file)!=sizeof(out) || fclose(file)!=0) return 7;',r'''if(!file) return 7;
        unsigned char bytes[8192];
        for(size_t off=0;off<sizeof(out);off+=sizeof(bytes)){
            size_t n=std::min(sizeof(out)-off,sizeof(bytes));
            if(fread(bytes,1,n,file)!=n || memcmp(bytes,out+off,n)) return 8;
        }
        if(fgetc(file)!=EOF || fclose(file)!=0)return 9;''')
    return once(s,"return fail || num_frames<1",'if(!fail)std::puts("END_BYTE_COMPARE");return fail || num_frames<1')

def folder(n):
    require(re.fullmatch(r"regionhd_\d{8}_\d{6}_\d{3}",n),"bad test id")
    d=SIM/n
    require(d.resolve()==d,"path")
    return d

def manifest(n,stage,create=False,files=False):
    cfg=check(stage)
    p=artifact(stage)
    d=folder(n)
    old,idx,_=verified(files)
    cpp=driver(old)
    rtl={f:sha(p/"src"/f) for f in idx["rtl"]}
    for f,h in rtl.items():require((h==idx["rtl"][f])==(f not in (CCL,TOP)),"source mismatch")
    desc=dict(name=n,stage=stage,reference=REF,pin=PIN,config=cfg,rtl=rtl,params=idx["params"],
        driver=hashlib.sha256(cpp).hexdigest(),builder=sha(Path(__file__)),
        compiler=sha(HERE/"build_region_hd.ps1"),train_only=True,board=False)
    if create:
        d.mkdir()
        write(d/"driver.cpp",cpp)
        write(d/"design.json",json.dumps(desc,sort_keys=True,indent=2).encode())
    require(get(d/"design.json")==desc and (d/"driver.cpp").read_bytes()==cpp,"harness mismatch")
    return desc

def verify(n,files=True):
    d=folder(n)
    r=get(d/"design.json")
    manifest(n,r["stage"],False,files)
    exe=d/"obj/check.exe"
    require(exe.resolve()==exe and sha(exe)==(d/"signed.txt").read_text(encoding="ascii").strip().lower(),"wrong executable")
    return r

if __name__=="__main__":
    if len(sys.argv)==3:manifest(*sys.argv[1:],True,True)
    else:verify(sys.argv[1])
    print("PASS candidate inputs",sys.argv[1])
