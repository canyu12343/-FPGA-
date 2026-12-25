"""Portable OSV9 job. Runs inside a disposable Linux directory. No sockets, board, model or real captures."""
import argparse,binascii,collections,hashlib,json,os,platform,re,shutil,struct,subprocess,sys,time,zlib
from pathlib import Path

HERE=Path(__file__).resolve().parent
W,H,COUNT=640,480,1200
APP=struct.Struct(">4sIHHHHIHhIBBBB")

def require(test,reason):
    if not test:raise ValueError(reason)

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def table(eye_swap):
    # Produce a diagnostic grid in the build directory. It is never a calibration.
    payload=b"".join(struct.pack("<4h",x*256,y*256,x*256,y*256) for y in range(31) for x in range(41))
    chunks=[]
    for i in range(0,len(payload),1024):
        b=payload[i:i+1024]
        packet=struct.pack("<HBBHH",0x55aa,0x10,1,i//1024,len(b))+b
        chunks.append(packet+struct.pack("<H",binascii.crc_hqx(packet,65535)))
    stream=b"".join(chunks)
    require(len(stream)==10268 and zlib.crc32(payload)==0x435594a2,"identity grid")
    text="""localparam integer V9_IMG_W=640;
localparam integer V9_IMG_H=480;
localparam integer V9_DMAX=96;
localparam integer V9_FRAC=6;
localparam integer V9_BUF_ROWS=16;
localparam integer V9_LOOKAHEAD_Y=1;
localparam integer V9_LOOKBACK_Y=0;
localparam integer V9_FX_INT=586;
localparam integer V9_FY_INT=586;
localparam integer V9_CX_INT=320;
localparam integer V9_CY_INT=240;
localparam integer V9_FB_MM_Q4=1140122;
localparam [15:0] V9_CFG_EPOCH=16'd1;
localparam [31:0] V9_GRID_CRC32=32'h435594a2;
localparam [31:0] V9_CALIB_ID=32'h09000001;
localparam [31:0] V9_WIRE_ID=32'h00000000;
localparam integer V9_SWAP=SWAP_VALUE,V9_BYTES=10268;
localparam V9_BOOT_PATH="grid_boot.hex";
""".replace("SWAP_VALUE",str(int(eye_swap)))
    return text,"".join(f"{i:02x}\n" for i in stream)

def make_stimulus(seed,swap):
    # Geometric moving foreground over a distinct background. No scene files.
    def lum(x,y,d):
        v=((x*0x9e3779b9+y*0x7f4a7c15+d*10007+seed*77)&0xffffffff)
        v=((v^(v>>15))*0x45d9f3b)&0xffffffff
        return 24+((v^(v>>16))%204)
    buf=bytearray()
    for f,d in enumerate((7,29,66)):
        for physical in range(2):
            i=physical^swap
            for y in range(H):
                for x in range(W):
                    u=x+d*i
                    front=141+f*13<=u<489-f*11 and 71+f*4<=y<407-f*2
                    buf.append(lum(u if front else x+3*i,y,f+1 if front else 0))
    require(len(buf)==W*H*6,"pattern")
    return buf

def evidence(d,frames,skew,mode,swap,check_synthetic=False):
    """Raw gigabit frames -> independent tuple/FCS/IP/descriptor audit."""
    log=(d/"run.log").read_text(encoding="utf-8-sig",errors="replace")
    require(log.count("PASS real RTL:")==1 and "FAIL " not in log,"simulation")
    labels={k:int(v) for k,v in re.findall(r"([a-z_]+)=(-?\d+)",log)}
    commits=list(range(1,frames+1))
    if mode in (1,2):commits.remove(2)
    require(labels["mode"]==mode and labels["accepted"]==labels["commits"]==labels["done"]==labels["display"]==len(commits)
            and labels["killed"]==labels["drops"]==labels["lost"]==frames-len(commits)
            and labels["skip"]==labels["over"]==labels["overflow"]==0 and labels["last_display"]==frames
            and labels["acks"]==10 and labels["rj"]==0,"counts")
    require(not re.search(r"rj=[1-9a-fA-F]|boot=\d/1",log),"join or ROM failure")
    require(0<labels["peak_left"]<16 and 0<labels["peak_right"]<16 and 0<labels["peak_net"]<16,"FIFO")
    line=round(-skew/1600)
    require(labels["dline"]==line,"signed skew")
    data=(d/"frames.wire").read_bytes()
    require(len(data)==labels["wire"] and len(data)%1366==0,"wire length")
    final=[]
    chunks=collections.defaultdict(list)
    for offset in range(0,len(data),1366):
        w=data[offset:offset+1366]
        require(w[:22]==b"\x55"*7+b"\xd5"+b"\xff"*6+bytes.fromhex("024f535600020800"),"Ethernet")
        require(zlib.crc32(w[8:-4])==int.from_bytes(w[-4:],"little"),"FCS")
        require(w[22:50].hex()=="4500053c0000400040112807c0a84d02ffffffffcb29cb2905280000","IPv4 and UDP")
        sig,f,i,n,x,y,cal,ep,delta,crc,flags,frac,stride,ver=APP.unpack_from(w,50)
        last=i==COUNT-1
        require((sig,n,x,y,cal,ep,delta,flags,frac,stride,ver)==
              (b"OSV9",COUNT,W,H,0,1,line,12+16*int(swap)+int(last),6,5,1),"descriptor")
        require(1<=f<=frames and i==len(chunks[f]) and i<n,"packet order")
        chunks[f].append(w[82:-4])
        if last:
            blob=b"".join(chunks[f])
            require(zlib.crc32(blob)==crc,"wire CRC32")
            require(blob==(d/f"core_{f}.raw").read_bytes(),"wire vs core")
            final.append(f)
        else:require(crc==0,"early CRC")
    require(final==([] if mode==3 else commits),"wrong frame publication")
    if mode==3:require(not data,"unplugged")
    if mode in (1,2):require(0<len(chunks[2])<COUNT,"incomplete frame must not be published")
    details=[]
    for f in commits:
        raw=(d/f"core_{f}.raw").read_bytes()
        require(len(raw)==W*H*5,"tuple count")
        h=collections.Counter()
        valid=0
        for k,(q,) in enumerate(struct.iter_unpack("<xxHx",raw)):
            require(q==65535 or q<6144,"Q6 range")
            if q!=65535:valid+=1
            if check_synthetic and 210<=k%W<420 and 140<=k//W<330:h[q]+=1
        r=dict(frame=f,sha256=sha(d/f"core_{f}.raw"),valid=valid)
        if check_synthetic:
            target=(7,29,66)[(f-1)%3]*64
            good=sum(n for q,n in h.items() if abs(q-target)<=64)
            r.update(target_q6=target,interior=len(range(210,420))*190,near=good)
            require(good*10>=r["interior"]*9,"constant-disparity patch <90% within one pixel")
        details.append(r)
    return dict(frames=frames,skew=skew,dline=line,mode=mode,swap=bool(swap),hdmi=labels["hdmi"],
        committed=commits,wire_frames=final,packets={k:len(v) for k,v in chunks.items()},fcs=len(data)//1366,
        fifo=[labels[k] for k in ("peak_left","peak_right","peak_net")],core=details,wire_sha256=sha(d/"frames.wire"))

def verify(root):
    manifest=root/"SHA256.json"
    records=json.loads(manifest.read_text())
    require(len(records)>40,"source count")
    for name,digest in records.items():
        f=(root/name).resolve(strict=True)
        require(root in f.parents and f.is_file() and sha(f)==digest,"source mismatch "+name)
    return sha(manifest)

def call(cmd,wd,log):
    print("Running",cmd[0],log.name,flush=True)
    with log.open("xb") as out:
        p=subprocess.run(cmd,cwd=wd,stdout=out,stderr=subprocess.STDOUT)
    require(p.returncode==0,"failed "+str(log))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--job",choices=("clean","short","lock","unplug","all"),default="all")
    parser.add_argument("--swap",action="store_true")
    parser.add_argument("--seed",type=int,default=27)
    parser.add_argument("--jobs",type=int,choices=range(1,5),default=2)
    parser.add_argument("--check",action="store_true")
    parser.add_argument("--out",type=Path,default=Path("dot_result"))
    a=parser.parse_args()
    fingerprint=verify(HERE)
    print("Verified",fingerprint)
    if a.check:return
    ver=shutil.which("verilator")
    require(ver and shutil.which("g++") and shutil.which("make"),"need Verilator 5, g++ and make in the execution environment")
    version=subprocess.check_output([ver,"--version"],text=True).strip()
    require(re.search(r"Verilator [5-9]\.",version),"Verilator 5+ required")
    d=a.out.resolve()
    d.mkdir(exist_ok=False,parents=True)
    start=time.monotonic()
    header,rom=table(a.swap)
    (d/"depth_profile.vh").write_text(header,encoding="ascii")
    (d/"grid_boot.hex").write_text(rom,encoding="ascii")
    (d/"pattern.bin").write_bytes(make_stimulus(a.seed,a.swap))
    files=sorted((HERE/"src").glob("*.v"))
    require(len(files)==42,"expected the 42 matching RTL sources")
    cmd=[ver,"--cc","--exe","--build","-j",str(a.jobs),"--Mdir",str(d/"obj"),
         "--top-module","tb_depth_stream_v9","-I"+str(d),"-CFLAGS","-std=c++17",
         *("-Wno-"+w for w in ("WIDTH","CASEINCOMPLETE","UNSIGNED","CMPCONST","UNUSED","DECLFILENAME","BLKSEQ",
                                   "PINMISSING","MULTIDRIVEN","LATCH")),
         str(HERE/"tb_depth_stream_v9.sv"),*map(str,files),str(HERE/"sim_depth_stream_v9.cpp")]
    call(cmd,d,d/"compile.log")
    require(verify(HERE)==fingerprint,"snapshot changed")
    output=dict(sha256=fingerprint,verilator=version,host=platform.system(),seed=a.seed,swap=a.swap,
          requested=a.job,synthetic=True,pattern=sha(d/"pattern.bin"),cases=[])
    for name,frames,skew,mode in (("clean",6,3030,0),("short",4,-3050,1),("lock",4,73,2),("unplug",3,-2800,3)):
        if a.job not in ("all",name):continue
        wd=d/name
        wd.mkdir()
        shutil.copyfile(d/"grid_boot.hex",wd/"grid_boot.hex")
        call([str(d/"obj/Vtb_depth_stream_v9"),str(frames),str(skew),str(mode),str(int(a.swap)),str(d/"pattern.bin")],wd,wd/"run.log")
        row=evidence(wd,frames,skew,mode,a.swap,True)
        row["log"]=(wd/"run.log").read_text()
        output["cases"].append(row)
        print(name,row["committed"],row["fifo"],flush=True)
    require(verify(HERE)==fingerprint,"sources changed")
    output["seconds"]=round(time.monotonic()-start,3)
    with (d/"result.json").open("x") as out:json.dump(output,out,indent=2)
    print("PASS",d/"result.json")
if __name__=="__main__":main()
