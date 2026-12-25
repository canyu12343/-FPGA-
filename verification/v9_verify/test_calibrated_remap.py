"""Replay B3 calibration only with a procedural image. No real box images used."""
import os,sys,re,json,shutil,hashlib,subprocess
from pathlib import Path
from datetime import datetime
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
TOOLS=Path("D:/cerc01/oss-cad-suite/bin")
os.environ["PATH"]=str(TOOLS)+os.pathsep+str(TOOLS.parent/"lib")+os.pathsep+os.environ["PATH"]
sys.path.insert(0,str(ROOT/"software/host_pc"))
import calibration_pack_v9 as cp
OUT=ROOT/"verification/board_test_kit/results_v9"
PACK=OUT/"calibration_packs/b3_160_diagnostic"


def samples(nodes,w,h,folder):
    with (folder/"expected.hex").open("x",encoding="ascii") as fp:
        for y in range(h):
            for x in range(w):
                bx,by=x//16,y//16
                dx,dy=x%16,y%16
                # Scalar integer oracle independent of the LUT expansion function.
                word=0
                for eye in (0,1):
                    def coord(k):
                        def mix(row):
                            return (16-dx)*int(nodes[row,bx,k])+dx*int(nodes[row,bx+1,k])
                        return (mix(by)*(16-dy)+mix(by+1)*dy+128)//256
                    u,v=coord(eye*2),coord(eye*2+1)
                    word|=(u&65535)<<(32*eye)
                    word|=(v&65535)<<(32*eye+16)
                    i,a=divmod(u,16);j,b=divmod(v,16)
                    if 0<=i<w-1 and 0<=j<h-1:
                        def pixel(xx,yy):return (37*xx+73*yy+31*eye+((xx*yy)%113))&255
                        def r(yy):return (16-a)*pixel(i,yy)+a*pixel(i+1,yy)
                        val=(r(j)*(16-b)+r(j+1)*b+128)//256
                        word|=val<<(64+8*eye)
                        word|=1<<(80+eye)
                print(f"{word:021x}",file=fp)


def run():
    output=OUT/("remap_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    output.mkdir()
    print(output)
    pack=json.loads((PACK/"manifest.json").read_text())
    for k,v in pack["hashes"].items():
        assert cp.digest(PACK/k)==v
    raw=ROOT/"verification/board_test_kit/results/03_calib_pairs/calib_real.json"
    assert cp.digest(raw)==pack["input_sha256"]
    cal=json.loads(raw.read_text(encoding="utf-8-sig"))
    nodes,meta,camera=cp.build(cal,epoch=pack["epoch"])
    assert nodes.tobytes()==(PACK/"grid_q4_le.bin").read_bytes()
    for bad,buf,reason in [(dict(cal,valid_pairs=10),64,"insufficient_pairs"),
                            (dict(cal,baseline_mm=32.4),64,"eye_order_or_baseline"),
                            (cal,8,"ring_too_short")]:
        try:cp.build(bad,epoch=9,buf_rows=buf)
        except ValueError as exc:assert reason in str(exc),exc
        else:raise AssertionError("bad profile accepted")
    cfg=meta["hardware_params"]
    assert cfg["FB_MM_Q4"]==round(-64*cal["P2"][0][3])
    shutil.copyfile(PACK/"grid_pair.hex",output/"grid_pair.hex")
    samples(nodes,cfg["IMG_W"],cfg["IMG_H"],output)
    files=[ROOT/s for s in ("hardware/fpga_core/grid_lut_interp.v","hardware/fpga_core/remap_bilinear.v",
                             "hardware/fpga_sys/remap_scheduler_v6.v","verification/v9_verify/tb_calibrated_remap.sv")]
    dig={p.name:cp.digest(p) for p in files}
    cp.save(output/"sources.json",dig)
    for what,params in [("legacy",(1,0,64,0,0)),
                        ("profile",(cfg["LOOKAHEAD_Y"],cfg["LOOKBACK_Y"],64,0,1)),
                        ("throttle",(cfg["LOOKAHEAD_Y"],cfg["LOOKBACK_Y"],16,1,1))]:
        top="tb_calibrated_remap"
        opts=[f"-P{top}.{k}={v}" for k,v in zip(("AHEAD","BACK","ROWS","STALL","CHECK"),params)]
        subprocess.run([TOOLS/"iverilog.exe","-g2012","-s",top,*opts,"-o",what+".vvp",*files],
                       cwd=output,check=True)
        r=subprocess.run([TOOLS/"vvp.exe",what+".vvp"],cwd=output,capture_output=True,text=True,timeout=120)
        (output/(what+".log")).write_text(r.stdout+r.stderr,encoding="utf8")
        print(what,r.stdout.splitlines()[0] if r.stdout else r.stderr,flush=True)
        assert r.returncode==0 and "RESULT" in r.stdout
        if what=="legacy":assert int(re.search(r"wrong=(\d+)",r.stdout)[1])>0
    assert all(cp.digest(p)==dig[p.name] for p in files)
    print("PASS calibration grid, profile, ring throttle and row guards")


if __name__=="__main__":run()
