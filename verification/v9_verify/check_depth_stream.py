"""Independently decode the RTL MAC and compare all VGA samples to a host golden model.
Only the three specified synthetic training stimuli in the Verilator snapshot are used.
"""
import argparse,hashlib,sys,json,os,site,csv,re
from pathlib import Path
from datetime import datetime
for key in ("OPENBLAS_NUM_THREADS","NUMBA_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[key]="1"
import numpy as np
sys.path.append(site.getusersitepackages())
from check_depth_wire import packets
from udp_depth_v9 import Decoder,Profile,SOURCE,DTYPE
from dot_worker import require,sha,evidence
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"verification/sim_python"))
BASE=ROOT/".sim_out/v9"
MATRIX=("3_3100_0","4_-3100_1","4_134_2","3_-2900_3")

def stream(name,compute):
    require(re.fullmatch(r"depth_\d{8}_\d{6}_\d{3}",name),"invalid simulation folder")
    d=BASE/name
    require((d/"status.txt").read_text().strip()=="failed=0","no complete matrix")
    sources={}
    for item in csv.DictReader((d/"hashes.csv").read_text(encoding="utf-8-sig").splitlines()):
        p=d/"src"/Path(item["Path"]).name
        require(sha(p)==item["Hash"].lower(),"source mismatch")
        sources[p.name]=sha(p)
    prof=json.loads((d/"src/depth_profile.json").read_text())
    require(prof["mode"]=="diagnostic_identity" and prof["wire_id"]==0,"diagnostic only")
    swap=prof["swap"]
    profile=Profile(swap=swap)
    raw=np.fromfile(d/"stimulus.bin",np.uint8).reshape(3,2,480,640)
    # Recreate the camera conversion without reading any disparity reference.
    lum=raw.astype(np.uint16)
    r,g=lum>>3,lum>>2
    y=(((r<<3)+(r>>2)+(g<<2)+(g>>4))>>1).astype(np.uint8)
    if swap:y=y[:,::-1]
    y[:,:,:,-1]=0
    y[:,:,-1,:]=0
    valid=np.ones((480,640),np.uint8)
    valid[-1,:]=valid[:,-1]=0
    if compute:from stereo_v6_golden import run_stereo_v6
    expected={}
    tests=[]
    hashes={}
    for k in ("hashes.csv","stimuli.csv","status.txt","stimulus.bin","verilate.log","compile.log"):
        hashes[k]=sha(d/k)
    for label in MATRIX:
        wd=d/label
        score=evidence(wd,*map(int,label.split("_")),swap)
        tests.append(score)
        dec=Decoder(profile,timeout=.3)
        published=[]
        for j,packet in enumerate(packets((wd/"frames.wire").read_bytes()) if score["fcs"] else []):
            result=dec.push(packet,SOURCE,j*0.00003)
            if result:
                f=result["frame_id"]
                require(result["raw"]==(wd/f"core_{f}.raw").read_bytes(),"host extraction")
                published.append(f)
        require(published==score["wire_frames"],"wire order")
        for v in score["core"]:
            index=(v["frame"]-1)%3
            p=wd/f"core_{v['frame']}.raw"
            z=np.fromfile(p,DTYPE).reshape(480,640)
            require(np.array_equal(z["left"],y[index,0]) and np.array_equal(z["right"],y[index,1]),"luma")
            if index not in expected:
                record=dict(frame_hash=sha(p))
                if compute:
                    a=run_stereo_v6(y[index,0],y[index,1],dmax=96,frac=6,ok_l=valid,ok_r=valid)
                    for k,g in (("q","ref_q"),("conf","ref_conf")):
                        mismatch=np.argwhere(z[k]!=a[g])
                        record[k]=dict(mismatches=len(mismatch),samples=307200,
                            expected=hashlib.sha256(a[g].astype(z[k].dtype).tobytes()).hexdigest(),
                            observed=hashlib.sha256(z[k].tobytes()).hexdigest(),
                            first=[[int(r),int(c),int(a[g][r,c]),int(z[k][r,c])] for r,c in mismatch[:5]])
                    del a
                expected[index]=record
                print(index,record,flush=True)
            require(expected[index]["frame_hash"]==sha(p),"recovery output altered for identical camera input")
        for s in ("run.log","frames.wire",*("core_%d.raw"%f for f in score["committed"])):hashes[label+"/"+s]=sha(wd/s)
        score["decoder"]=dict(dec.counts)
    return dict(simulation=name,sources=sources,hashes=hashes,profile=prof,tests=tests,golden=expected,
        tools={p.relative_to(ROOT).as_posix():sha(p) for p in (Path(__file__),Path(__file__).with_name("dot_worker.py"),
          Path(__file__).with_name("check_depth_wire.py"),ROOT/"software/host_pc/udp_depth_v9.py",
          ROOT/"verification/sim_python/stereo_v6_golden.py",ROOT/"verification/sim_python/stereo_v5_golden.py")})

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("name")
    a=ap.parse_args()
    proof=stream(a.name,True)
    dest=ROOT/"verification/board_test_kit/results_v9"/("depth_proof_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with dest.open("x") as f:json.dump(proof,f,sort_keys=True,indent=2)
    print(dest)
    require(all(not v[k]["mismatches"] for v in proof["golden"].values() for k in ("q","conf")),"reference differences")
    print("PASS three unique RGB565 exposures, independent stereo depth, 4 asynchronous scenarios")
