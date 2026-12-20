"""One OSC9 integrated board test. Peripheral models are in the bench only."""
import argparse,hashlib,json,platform,re,struct,subprocess,zlib
from pathlib import Path
from dot_worker import make_stimulus,require as check,sha,table

ROOT=Path(__file__).resolve().parent
OUT=ROOT/"osc9_result"
CASES=[("valid",3,310,0),("short",4,-310,1),("unlock",4,134,2),("unplug",3,-290,3),("skew",1,1690,4)]
def hashb(blob):return hashlib.sha256(blob).hexdigest()


def audit(d,n,skew,mode,log):
    wire=(d/"frames.wire").read_bytes()
    check("FAIL" not in log and "PASS" in log,"monitor failed")
    if mode==4:
        check("PASS exact gate" in log and not wire and not list(d.glob("core_*.raw")),"unsafe skew")
        return dict(blocked=True)
    frames=[i for i in range(1,n+1) if not (mode in (1,2) and i==2)]
    check(len(wire)%1494==0 and "PASS integrated OSC9" in log,"wire")
    app=struct.Struct(">4sIHHHHIHhIBBBB")
    ext=struct.Struct(">QiHHIIIIHHHHHHHHiiiI")
    rows={}
    certs={}
    for offset in range(0,len(wire),1494):
        b=wire[offset:offset+1494]
        check(b[:22]==b"\x55"*7+b"\xd5"+b"\xff"*6+bytes.fromhex("024f535600020800"),"L2")
        check(zlib.crc32(b[8:-4])==int.from_bytes(b[-4:],"little"),"FCS")
        ip=struct.unpack(">10H",b[22:42])
        check(ip[:5]==(0x4500,1468,0,0x4000,0x4011) and ip[6:]==(0xc0a8,0x4d02,65535,65535)
              and (sum(ip)&65535)+(sum(ip)>>16)==65535,"ip checksum")
        check(struct.unpack(">4H",b[42:50])==(52010,52010,1448,0),"UDP")
        sig,seq,i,num,w,h,cid,epoch,line,crc,flags,frac,stride,version=app.unpack(b[50:82])
        end=i==1599
        check((sig,num,w,h,cid,epoch,line,flags,frac,stride,version)==
              (b"OSC9",1600,640,480,0,1,0,12+int(end),6,7,2),"OSC9 header")
        parts=rows.setdefault(seq,[])
        check(0<seq<=n and len(parts)==i and i<1600,"sequence")
        parts.append(b[146:-4])
        if not end:
            check(not crc and not any(b[82:146]),"premature stats")
            continue
        raw=b"".join(parts)
        check(raw==(d/f"core_{seq}.raw").read_bytes() and zlib.crc32(raw)==crc,"wire vs final")
        stats=ext.unpack(b[82:146])
        tick,dt,lh,rh,loc,alert,total,excluded,q,x,y,st,*rest=stats
        check(abs(dt+skew*1.125)<=3 and lh==rh==1800 and abs(dt)<=min(lh,rh),"phase")
        check(0<loc<=rest[-1] and 0<alert<=1350000 and alert<=rest[-1],"delay")
        check(st&0x8fff==0x8fff and st&0x1000==0 and not any(rest[:-1]),"uncalibrated")
        certs[seq]=stats
    check(list(certs)==([] if mode==3 else frames),"terminal ids")
    if mode==3:check(not wire,"link")
    if mode in (1,2):check(0<len(rows.get(2,()))<1600,"bad frame published")
    outputs={}
    for f in frames:
        raw=(d/f"core_{f}.raw").read_bytes()
        check(len(raw)==7*640*480,"pixel count")
        original=bytearray()
        nearest,ix,bad,masked,agree=0,0,0,0,0
        for k,(_,_,l,r,q,c) in enumerate(struct.iter_unpack("<BBBBHB",raw)):
            check(q==65535 or q<6144,"invalid code")
            original.extend((l,r,q&255,q>>8,c))
            bad+=not 0<q<6144
            if c&18!=2 or not 0<q<6144:masked+=1
            elif q>nearest:nearest,ix=q,k
            if 210<=k%640<420 and 140<=k//640<330:
                agree+=abs(q-64*(7,29,66)[(f-1)%3])<=64
        if f in certs:
            check(certs[f][6:11]==(bad,masked,nearest,ix%640,ix//640),"descriptor vs raster")
        check(agree>=.99*39900,"known shift")
        outputs[f]=dict(payload=hashb(raw),previous=hashb(original),near=agree,invalid=bad)
    return dict(frames=outputs,stats=certs,counts={k:len(v) for k,v in rows.items()},packets=len(wire)//1494)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",action="store_true")
    a=cli.parse_args()
    manifest=json.loads((ROOT/"job.json").read_bytes())
    for k,h in manifest.items():
        check(re.fullmatch(r"\w+\.(v|cpp|sv|py|vh|hex)",k) and sha(ROOT/k)==h,k)
    check(len(manifest)==47,"manifest count")
    digest=sha(ROOT/"job.json")
    print("Verified",digest,flush=True)
    if a.check:return
    check(platform.system()=="Linux","Linux required")
    OUT.mkdir()
    images=make_stimulus(27,False)
    (OUT/"input.bin").write_bytes(images)
    build=OUT/"obj"
    switches="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ PINMISSING MULTIDRIVEN LATCH".split()
    top="tb_contest_stream_v9"
    cmd=["verilator","--cc","--exe","--build","-j","2","--Mdir",str(build),
         "--top-module",top,"-I"+str(ROOT),"-CFLAGS","-std=c++17","-MAKEFLAGS","OPT_FAST=-O2",
         *["-Wno-"+w for w in switches],top+".sv",*sorted(k for k in manifest if k.endswith(".v")),
         str(ROOT/"sim_contest_stream_v9.cpp")]
    r=dict(manifest=digest,system="Linux",pattern=hashb(images),cases={})
    with (OUT/"compile.log").open("xb") as log:
        proc=subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
    r["compile"]=proc.returncode
    if proc.returncode:
        r["errors"]=(OUT/"compile.log").read_text(errors="replace")[-4000:]
    else:
        for tag,n,skew,mode in CASES:
            d=OUT/tag
            d.mkdir()
            (d/"grid_boot.hex").write_bytes((ROOT/"grid_boot.hex").read_bytes())
            with (d/"run.log").open("xb") as log:
                pr=subprocess.run([str(build/("V"+top)),str(n),str(skew),str(mode),"0",str(OUT/"input.bin")],
                                  cwd=d,stdout=log,stderr=subprocess.STDOUT)
            log=(d/"run.log").read_text(errors="replace")[-6000:]
            case=r["cases"][tag]=dict(exit=pr.returncode,log=log)
            try:
                check(pr.returncode==0,"simulation")
                case.update(audit(d,n,skew,mode,log))
            except Exception as e:case["failure"]=str(e) or type(e).__name__
            print(tag,case.get("failure","PASS"),log[-210:],flush=True)
    p=OUT/"contest.json"
    p.write_text(json.dumps(r,indent=2),encoding="ascii")
    print(p,sha(p),flush=True)
    if r["compile"] or any("failure" in x for x in r["cases"].values()):raise SystemExit(1)
if __name__=="__main__":main()
