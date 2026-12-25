"""Exercise the real UDP framer and the two-eye calibration commit path."""
import sys,struct,json,re,binascii,zlib,hashlib,subprocess,shutil
from datetime import datetime
from test_calibrated_remap import ROOT,TOOLS,OUT,cp,samples,np

PACK=OUT/"calibration_packs/b3_160_guard"


def package_tests(folder):
    W,H=512,160
    gw,gh=W//16+1,H//16+1
    payload=bytes((i*73+i//17+i//163)%256 for i in range(gw*gh*8))
    a,b,c=cp.grid_datagrams(payload,9)

    def remake(row,body,ep=9):
        p=struct.pack("<HBBHH",0x55aa,0x10,ep,row,len(body))+body
        return p+struct.pack("<H",binascii.crc_hqx(p,0xffff))

    bad=b[:222]+bytes([b[222]^2])+b[223:]
    data=dict(A=a,B=b,C=c,SHORT=remake(0,payload[:816]),ALT=remake(1,bad[8:-2]),
              BAD=bad,OLD=remake(0,a[8:-2],8),ALIAS=remake(0x4000,a[8:-2]),
              EMPTY=remake(0,b""),LONG=remake(0,payload[:1100]))
    stream=b""
    with (folder/"grid_cases.vh").open("x") as f:
        print(f"localparam W={W},H={H},GW={gw},COUNT={gw*gh};",file=f)
        print(f"localparam [31:0] CRC=32'h{zlib.crc32(payload):08x};",file=f)
        for name,blk in data.items():
            print(f"localparam {name}={len(stream)},N{name}={len(blk)};",file=f)
            stream+=blk
        print(f"localparam SIZE={len(stream)};",file=f)
    (folder/"udp.hex").write_text("".join(f"{q:02x}\n" for q in stream))
    (folder/"nodes.hex").write_text("".join(f"{q:016x}\n" for q in np.frombuffer(payload,dtype="<u8")))


def profile_tests(folder):
    meta=json.loads((PACK/"manifest.json").read_text(encoding="utf8"))
    for name,sha in meta["hashes"].items():assert cp.digest(PACK/name)==sha
    raw=ROOT/"verification/board_test_kit/results/03_calib_pairs/calib_real.json"
    assert cp.digest(raw)==meta["input_sha256"]
    nodes,info,_=cp.build(json.loads(raw.read_text(encoding="utf-8-sig")),epoch=meta["epoch"])
    assert zlib.crc32(nodes.tobytes())==meta["grid_crc32"]==info["grid_crc32"]
    packet,=cp.grid_datagrams(nodes.tobytes(),meta["epoch"])
    assert packet==(PACK/"lut_packets/0000.bin").read_bytes() and len(packet)==802
    samples(nodes,160,120,folder)
    (folder/"cal.hex").write_text("".join(f"{q:02x}\n" for q in packet))
    shutil.copyfile(PACK/"rectified_params.vh",folder/"rectified_params.vh")


def run():
    tests=sys.argv[1:] or ["tb_grid_commit","tb_profile_top","tb_frame_admit_v4","tb_stereo_vision_top","tb_udp_packet_framer"]
    folder=OUT/("grid_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    folder.mkdir(parents=True)
    print(folder,flush=True)
    areas={"tb_grid_commit":"verification/v9_verify","tb_profile_top":"verification/v9_verify",
           "tb_frame_admit_v4":"hardware/fpga_sys","tb_stereo_vision_top":"hardware/fpga_sys","tb_udp_packet_framer":"hardware/fpga_sys"}
    if "tb_grid_commit" in tests:package_tests(folder)
    if "tb_profile_top" in tests:profile_tests(folder)
    script=ROOT/"verification/v9_verify/run_frames.ps1"
    rtl=[ROOT/"hardware"/s for s in re.findall(r'"(fpga_\w+/\w+\.v)"',script.read_text(encoding="utf8").split("$cfg=")[0])]
    assert len(rtl)>=22
    full=list(dict.fromkeys(rtl+[ROOT/"hardware/fpga_sys/grid_commit_v9.v"]))
    bench=[ROOT/areas[k]/(k+(".sv" if k.startswith(("tb_grid","tb_profile")) else ".v")) for k in tests]
    tracked=full+bench+[script,ROOT/"software/host_pc/calibration_pack_v9.py",ROOT/"verification/v9_verify/test_calibrated_remap.py",__file__]
    # Legacy benches load vectors relative to the working directory.
    vectors=set()
    for bench_path in bench:
        vectors.update(re.findall(r'\$readmemh\("(verification/sim_python/vectors/\w+\.hex)"',bench_path.read_text(encoding="utf8")))
    for rel in sorted(vectors):
        (folder/rel).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/rel,folder/rel)
        tracked.append(ROOT/rel)
    dig={str(p):cp.digest(cp.Path(p)) for p in tracked}
    cp.save(folder/"sources.json",dig)
    for top,test in zip(tests,bench):
        files=(full if top in ("tb_grid_commit","tb_profile_top") else rtl)
        cmd=[str(TOOLS/"iverilog.exe"),"-g2012","-s",top,"-o",top+".vvp",*map(str,files),str(test)]
        c=subprocess.run(cmd,cwd=folder,capture_output=True,text=True,errors="replace",timeout=120)
        (folder/(top+"_compile.log")).write_text(c.stdout+c.stderr,encoding="utf8")
        if c.returncode:raise RuntimeError(c.stderr[:3000])
        r=subprocess.run([TOOLS/"vvp.exe",top+".vvp"],cwd=folder,capture_output=True,text=True,
                         errors="replace",timeout=480)
        (folder/(top+".log")).write_text(r.stdout+r.stderr,encoding="utf8")
        print(top,r.returncode,r.stdout[-450:],r.stderr[-200:],flush=True)
        assert r.returncode==0 and "PASS " in r.stdout and "FAIL" not in r.stdout and "FATAL" not in r.stdout and "ERROR:" not in r.stdout+r.stderr
    assert all(cp.digest(cp.Path(k))==v for k,v in dig.items())
    cp.save(folder/"status.json",dict(passed=tests))
    print("PASS",len(tests),"testbenches")


if __name__=="__main__":run()
