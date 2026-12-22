"""Exercise all row crossings, slots, ties, eligibility and sign cases in Icarus."""
from portable_e99 import project,verify,address,ROOT,HERE,xyz,datetime,argparse,sha,check
from pathlib import Path
import numpy as np
import os,subprocess


def check_header(run):
    _,camera,_=verify(run,*address())
    stamp=datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    d=ROOT/".sim_out"/"v11"/("slots_"+stamp)
    d.mkdir(parents=True,exist_ok=False)
    params=camera.wire.constants
    rng=np.random.default_rng(93385)
    q=rng.integers(0,6500,307200,dtype=np.uint16)
    c=rng.integers(0,256,307200,dtype=np.uint8)
    # Whole cells tied, invalid sentinels and boundary conditions in all quadrants.
    for s in (0,105600,205440,302400):
        q[s:s+192]=65535
        q[s+192:s+1152]=np.repeat([0,127,128,6143,6144],192)
        c[s:s+1152]=0xc3
        for i in range(4):
            o=s+1152+i*192
            q[o:o+192]=128
            c[o:o+192]=0
            c[o+xyz.PROBES[i]:o+192:24]=0xc3
    raw=(c.astype(np.uint32)<<16)|q
    np.savetxt(d/"input.hex",raw,fmt="%06x")
    root=Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env=dict(os.environ,PATH=f'{root}/bin;{root}/lib;'+os.environ["PATH"])
    defines=[f"-D{k}={v}" for k,v in zip(("STEP","XC","YC","FB"),params)]
    subprocess.run([root/"bin/iverilog.exe","-g2012","-s","tb_xyz8_v12","-o","test.vvp",*defines,
           HERE/"tb_xyz8_v12.sv",project(run)/"src/xyz8_v12.v"],check=True,env=env,cwd=d)
    subprocess.run([root/"bin/vvp.exe","test.vvp"],check=True,env=env,cwd=d,timeout=240)
    b=(d/"observed.bin").read_bytes()
    e=xyz.reference(q.reshape(480,640),c.reshape(480,640),params).tobytes()
    if e!=b:
        for i in range(min(len(e),len(b))//8):
            s=slice(i*8,i*8+8)
            if e[s]!=b[s]:raise ValueError((i,e[s].hex(),b[s].hex()))
        raise ValueError((len(e),len(b)))
    pts=np.frombuffer(b,xyz.POINT)
    yes=pts["slot"]<192
    print("PASS",len(pts),int(yes.sum()),len(b),sha(b),d.name)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run")
    check_header(parser.parse_args().run)
