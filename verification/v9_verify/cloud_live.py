"""Functional integration job for the elastic OSC9 board. Uses generated pixels only."""
from pathlib import Path
import sys,platform,struct,subprocess,re,json,zlib
from dot_worker import require as check,sha
from cloud_contest import hashb,audit
from live_fixtures import CID,stimulus,vector,harness,ports

HERE=Path(__file__).resolve().parent
OUT=HERE/"live_logs"
CASES=[("normal",3,310,0),("late",3,-310,5),("short",4,-310,1),("unlock",4,134,2),
       ("unplug",3,-290,3),("skew",1,1690,4)]
WARP=[("remap",3,310,0),("remap_late",3,-310,5)]
TOP="tb_contest_stream_v9"


def verify_warp(d,n,skew,log):
    check("PASS integrated" in log and "FAIL" not in log,"bench")
    blob=(d/"frames.wire").read_bytes()
    check(len(blob)==1494*1600*n,"wire length")
    lights={int(i):(int(k),int(state)) for i,k,state in re.findall(r"lamp for (\d+) = (\d+), cert=(\d+)",log)}
    rows,certs={},{}
    for t in range(n):
        i=t+1
        raw=bytearray()
        for b in range(1600):
            j=(1600*t+b)*1494
            a=blob[j:j+1494]
            check(a[:22]==b"\x55"*7+b"\xd5"+b"\xff"*6+bytes.fromhex("024f535600020800"),"header")
            check(zlib.crc32(a[8:-4])==int.from_bytes(a[-4:],"little"),"FCS")
            parts=struct.unpack(">10H",a[22:42])
            check(parts[:5]==(0x4500,1468,0,0x4000,0x4011) and parts[6:]==(0xc0a8,0x4d02,65535,65535)
                  and (sum(parts)&65535)+(sum(parts)>>16)==65535,"ipv4")
            check(struct.unpack(">4H",a[42:50])==(52010,52010,1448,0),"UDP")
            end=b==1599
            k=struct.unpack(">4sIHHHHIHhIBBBB",a[50:82])
            raw+=a[146:-4]
            expected_crc=zlib.crc32(raw) if end else 0
            check(k==(b"OSC9",i,b,1600,640,480,CID,1,0,expected_crc,14+end,6,7,2),"descriptor")
            if not end:check(not any(a[82:146]),"partial certificate")
        check(raw==(d/f"core_{i}.raw").read_bytes(),"network vs raw")
        stats=struct.unpack(">QiHHIIIIHHHHHHHHiiiI",a[82:146])
        tick,dt,lh,rh,loc,alert,total,excluded,q,x,y,status,*rest=stats
        certs[i]=stats
        check(abs(dt+skew*1.125)<=3 and lh==rh==1800 and abs(dt)<=min(lh,rh),"skew")
        check(not t or tick==certs[t][0]+900000,"frame interval")
        check(0<loc<=rest[-1] and 0<alert<=1350000 and alert<=rest[-1],"latency")
        check(status&0xe000==0xc000,"CCL or alarm invalid")
        peak=pos=bad=ignored=agree=0
        red=[0]*5;amber=[0]*5
        for k,(left,right,l,r,v,conf) in enumerate(struct.iter_unpack("<BBBBHB",raw)):
            check(v==65535 or v<6144,"invalid code")
            bad+=not 0<v<6144
            if conf&18!=2 or not 0<v<6144:ignored+=1
            else:
                if v>peak:peak,pos=v,k
                j=k%640//128
                red[j]+=v*600>=1140122
                amber[j]+=v*1200>=1140122
            if 210<=k%640<420 and 140<=k//640<330:
                agree+=abs(v-64*(7,29,66)[t%3])<=64
        check(stats[6:11]==(bad,ignored,peak,pos%640,pos//640),"stats vs pixels")
        check(agree>=.99*39900,"disparity in central region")
        sectors=[2 if r>=24 else 1 if a>=24 else 0 for r,a in zip(red,amber)]
        alarm=max(sectors) if 307200-ignored>=4096 else 3
        check((status&4095)==((alarm<<10)|sum(v<<(2*k) for k,v in enumerate(sectors))),"sector oracle")
        check(lights[i]==((1,2,4,6)[alarm],status),"LED vs certificate")
        rows[i]=dict(payload=hashb(raw),near=agree,invalid=bad,alarm=alarm,led=lights[i][0],sectors=sectors)
    return dict(frames=rows,stats=certs,packets=n*1600)


def build(root,manifest,warp):
    h,hextext=vector(warp)
    root.mkdir()
    (root/"depth_profile.vh").write_text(h,encoding="ascii")
    (root/"grid_boot.hex").write_text(hextext,encoding="ascii")
    (root/(TOP+".sv")).write_text(ports((HERE/(TOP+".sv")).read_text()))
    cpp="sim_contest_stream_v9.cpp"
    (root/cpp).write_text(harness((HERE/cpp).read_text(),warp))
    pattern=stimulus(warp)
    (root/"input.bin").write_bytes(pattern)
    switches="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ PINMISSING MULTIDRIVEN LATCH".split()
    obj=root/"obj"
    cmd=["verilator","--cc","--exe","--build","-j","2","--Mdir",str(obj),"--top-module",TOP,
         "-I"+str(root),"-CFLAGS","-std=c++17","-MAKEFLAGS","OPT_FAST=-O2",
         *["-Wno-"+w for w in switches],str(root/(TOP+".sv")),
         *[str(HERE/k) for k in sorted(manifest) if k.endswith(".v")],str(root/cpp)]
    info=dict(pattern=hashb(pattern),grid=sha(root/"grid_boot.hex"),header=sha(root/"depth_profile.vh"),cases={})
    with (root/"build.log").open("xb") as f:
        proc=subprocess.run(cmd,cwd=root,stdout=f,stderr=subprocess.STDOUT)
    info["compile"]=proc.returncode
    if proc.returncode:
        info["errors"]=(root/"build.log").read_text(errors="replace")[-3500:]
        print(info["errors"],flush=True)
        return info
    for tag,n,skew,mode in (WARP if warp else CASES):
        d=root/tag
        d.mkdir()
        (d/"grid_boot.hex").write_text(hextext,encoding="ascii")
        with (d/"run.log").open("xb") as f:
            proc=subprocess.run([str(obj/("V"+TOP)),str(n),str(skew),str(mode),"0",str(root/"input.bin")],
                                 cwd=d,stdout=f,stderr=subprocess.STDOUT)
        log=(d/"run.log").read_text(errors="replace")[-4800:]
        item=info["cases"][tag]=dict(exit=proc.returncode,log=log)
        try:
            check(not proc.returncode,"monitor")
            result=verify_warp(d,n,skew,log) if warp else audit(d,n,skew,mode,log)
            item.update(result)
        except Exception as e:item["failure"]=str(e) or type(e).__name__
        print(tag,item.get("failure","PASS"),log[-270:],flush=True)
    return info


def main():
    manifest=json.loads((HERE/"job.json").read_bytes())
    for k,h in manifest.items():
        check(re.fullmatch(r"\w+\.(v|sv|cpp|py)",k) and sha(HERE/k)==h,k)
    check(len(manifest)==49 and len([k for k in manifest if k.endswith(".v")])==43,"source set")
    digest=sha(HERE/"job.json")
    print("Verified",digest,flush=True)
    if sys.argv[1:]==["--check"]:
        for flag in False,True:
            vector(flag)
            harness((HERE/"sim_contest_stream_v9.cpp").read_text(),flag)
        ports((HERE/(TOP+".sv")).read_text())
        return
    check(platform.system()=="Linux","Linux")
    OUT.mkdir()
    r=dict(manifest=digest,system="Linux",cases={})
    for tag,flag in (("identity",False),("synthetic",True)):
        a=r["cases"][tag]=build(OUT/tag,manifest,flag)
        p=OUT/("osc9_live_"+digest[:12]+".json")
        p.write_text(json.dumps(r,indent=2),encoding="ascii")
        print(p,sha(p),flush=True)
    if any(a["compile"] or any("failure" in b for b in a["cases"].values()) for a in r["cases"].values()):
        raise SystemExit(1)
if __name__=="__main__":main()
