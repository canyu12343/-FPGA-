"""Core-only, identical RTL for PnR and 30-frame simulation, two historical references."""
from pathlib import Path
import sys, re, json
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"verification/v9_verify"))
from compare_frames import compare,frames,require,digest,sources
REF=ROOT/"verification/board_test_kit/results_v9/A3_20261220_120744_378"

def verify(folder):
    require(folder.resolve().parent==ROOT/"board_test_kit/results_v10","unexpected directory")
    which=json.loads((folder/"strategy.json").read_bytes())
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",which["pnr"]) and which["frames"]==30 and
            which["top"]=="stereo_vision_top","expected II1 30")
    pnr=ROOT/".sim_out/pds_v10"/which["pnr"]
    a=compare(folder,pnr)
    inputs=sources(folder/"hashes.csv")
    expected=set(Path(line).name for line in (folder/"compiled.txt").read_text().splitlines())
    require(len(expected)==23 and set(inputs)==expected|{"production_config_v7.json","sim_720p_verilator_v7.cpp"},
            "wrong source set")
    require("grid_commit_v9.v" in inputs and 'sgm_feedback_v6.v' in inputs,"missing core")
    data,fh=frames(folder)
    old,ah=frames(REF)
    require(data==old,"v9 counter/CRC disagreement")
    for f in (folder,REF):
        raw=(f/"swap1_II1_run.log").read_text(encoding="utf-8-sig")
        require(raw.count("grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730")==1,"grid not installed")
        require(len({r["crc32"] for r in data})==30,"repeated test image")
    params=(folder/"swap1_II1_params.txt").read_text(encoding="utf-8-sig").splitlines()
    require("-GFB_MODE_II2=0" in params and "-GIMG_H=720" in params and "-GIMG_W=1280" in params,"mode mismatch")
    return dict(a,v9_ref=ah,pnr_run=which["pnr"],verilator=fh,rtl_files=len(expected),
                all_frames_equal=True,board=False,grid="identity",core_only=True)
if __name__=="__main__":
    require(re.fullmatch(r"A3_\d{8}_\d{6}_\d{3}",sys.argv[1]),"unexpected ID")
    p=ROOT/"board_test_kit/results_v10"/sys.argv[1]
    print(json.dumps(verify(p),indent=2))
