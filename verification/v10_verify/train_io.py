"""Only the already sealed VGA TRAIN corpus may enter this harness.

The predictor sees the four planes and the assumed intrinsics. The locator
snapshot is a previous measurement, recomputed separately on raw inputs for a
release check. Truth is reconstructed only in evaluation, after predictions.
"""
import os, sys, json, hashlib
from pathlib import Path
from datetime import datetime
ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "board_test_kit/results_v10"
SIM = ROOT / ".sim_out/v10"
for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[key] = "1"
os.environ.setdefault("NUMBA_CACHE_DIR",str(SIM / "nb"))
sys.path[1:1] = [str(ROOT/s) for s in ("verification/v9_verify","software/host_pc","verification/sim_python")]
from workstation_depth_v9 import cv2, np
cv2.setNumThreads(1)
INDEX = SIM/"inputs.json"
META = SIM/"groups.json"
VGA = ROOT/".sim_out/v9/desk_dev_20261220_222420_495148"
def require(ok, why):
    if not ok:raise ValueError(why)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def stamp():return datetime.now().strftime("%Y%m%d_%H%M%S_%f")
def dump(obj):
    return json.dumps(obj,sort_keys=True,allow_nan=False,separators=(",",":"),ensure_ascii=False).encode()
def store(p,obj,check=False):
    b=dump(obj)
    if check and p.is_file(): require(p.read_bytes()==b,f"changed {p}")
    else:
        p.parent.mkdir(parents=True,exist_ok=True)
        with p.open("xb") as f:f.write(b)
    return hashlib.sha256(b).hexdigest()
def get(p):return json.loads(p.read_bytes())
def image(h):
    require(len(h)==64 and not set(h)-set("0123456789abcdef"),"invalid hash")
    b=(VGA/(h+".raw")).read_bytes()
    n=640*480
    require(len(b)==5*n and hashlib.sha256(b).hexdigest()==h,"changed pixels")
    def a(i,d="u1"):return np.frombuffer(b,d,count=n,offset=i*n).reshape(480,640)
    return a(0),a(1),a(2,"<u2"),a(4)
def prepare():
    from surface_context import scenes
    from desk_dev_source import STORE
    require(VGA==STORE,"wrong bank")
    inputs,labels={},{}
    for name,row,loc in scenes():
        k=str(len(inputs))
        loc.pop("ms",None)
        inputs[k]=dict(raw=row["raw"],cal=row["cal"],loc=loc)
        labels[k]=dict(key=row["key"],shape=row["shape"])
    require(len(inputs)==572 and len(set(t["raw"] for t in inputs.values()))==452,"wrong population")
    print(store(INDEX,inputs,True),store(META,labels,True),flush=True)
def catalog():
    require(sha(INDEX)==INPUT_SHA and sha(META)==META_SHA,"changed VGA index")
    return get(INDEX),get(META)
INPUT_SHA="53ee24b45511bf415cabdb53dda803842d6d9139d5350acea48a8f876adf77c9"
META_SHA="97ce8b60afb828d1268cfdabb8249ce5fb8b201204e9f96f1dd1639cb7525ee1"
if __name__=="__main__":prepare()
